"""mm_arm.backend：UR 的传输层（真 socket / 回环）。

三个连接（UR 固定端口，见 :mod:`mm_arm.protocol`）
--------------------------------------------------
- ``30001``：发 URScript，保持长连接。发 ``servoj`` 流时这条连接就是一个长程序，
  断开即停（UR 的 watchdog 行为，正好是我们要的安全网）。
- ``30003``：只收，10~125 Hz 推二进制状态包。
- ``29999``：Dashboard，纯文本命令，一问一答。

两个后端
--------
- ``UrSocketBackend``：真实 UR。只用标准库 ``socket``；Windows 上**可以 import**，
  只有实例化时才连，连不上抛 ``UrError``（不是 ``ImportError``）。
- ``UrLoopbackBackend``：不接硬件的假 UR。按 125 Hz 产生状态包，``servoj`` 让它按
  限速逼近目标、``movej`` 直接到位；所有收到的脚本原文留档，供自检断言。

并发
----
两个后端都**不是线程安全的**。``base_node`` 用单线程执行器，收发都在定时器回调里。

重要性等级：A（传输层失败必须抛异常，不能静默丢帧——臂会按旧目标继续走）。
"""

from __future__ import annotations

import math
import socket
import struct
import time
from abc import ABC, abstractmethod
from collections import deque

from mm_arm.protocol import (
    DEFAULT_MOVEJ_ACCEL,
    DEFAULT_MOVEJ_SPEED,
    DOF,
    MIN_PACKET_LEN,
    OFFSET_DIGITAL_IN,
    OFFSET_Q_ACTUAL,
    OFFSET_Q_TARGET,
    OFFSET_QD_ACTUAL,
    OFFSET_TIME,
    OFFSET_TOOL_VECTOR,
    PORT_DASHBOARD,
    PORT_PRIMARY,
    PORT_REALTIME,
    UrState,
    parse_realtime_packet,
)


class UrError(RuntimeError):
    """UR 通信失败（连接、发送、接收、超时）。

    重要性等级：A。节点不能吞掉它继续发运动指令。
    """


class BackendUnavailable(UrError):
    """当前环境连不上 UR（网线没插、IP 错、控制器没开机）。

    重要性等级：B。自检用它区分"环境不可用"和"代码错"。
    """


class UrBackend(ABC):
    """UR 传输后端抽象基类。

    重要性等级：A（上层只依赖这层，换 RTDE 或 URSim 时不改任务代码）。
    """

    @abstractmethod
    def connect(self) -> None:
        """建立连接。

        异常：
            BackendUnavailable: 目标不可达。
        重要性等级：A。
        """

    @abstractmethod
    def send_script(self, script: str) -> None:
        """发一段 URScript（不带结尾换行，后端负责补）。

        异常：
            UrError: 连接已断。
        重要性等级：A。
        """

    @abstractmethod
    def recv_state(self) -> UrState | None:
        """非阻塞取一帧最新状态；暂时没有返回 None。

        异常：
            UrError: 连接异常断开。
        重要性等级：A。
        """

    @abstractmethod
    def dashboard(self, command: str, timeout: float = 2.0) -> str:
        """发一条 dashboard 文本命令并返回应答行。

        异常：
            UrError: 超时或连接断开。
        重要性等级：A。
        """

    @abstractmethod
    def close(self) -> None:
        """关闭所有连接；必须可重复调用。重要性等级：A。"""

    #: 收到过的脚本原文（自检断言用；真实后端也记，方便现场排查）。
    sent_scripts: deque[str]


# ---------------------------------------------------------------------------
# 真实 UR
# ---------------------------------------------------------------------------


class UrSocketBackend(UrBackend):
    """连真实 UR 控制柜。

    参数：
        host: 控制柜 IP（示教器里设的静态地址）。
        script_port: 默认 30001。
        state_port: 默认 30003。
        dashboard_port: 默认 29999。
        connect_timeout: 单次连接超时，s。
    重要性等级：A。

    注意：
        UR 的 30001 在**程序执行完**才关闭连接。持续发 ``servoj`` 相当于一个长程序，
        连接会一直保持；一旦断开，UR 会按 watchdog 停下机械臂——这是期望行为，
        不要在断开后自动重发最后一条 servoj。
    """

    def __init__(
        self,
        host: str,
        script_port: int = PORT_PRIMARY,
        state_port: int = PORT_REALTIME,
        dashboard_port: int = PORT_DASHBOARD,
        connect_timeout: float = 3.0,
        send_timeout: float = 0.05,
    ) -> None:
        self.host = host
        self.script_port = script_port
        self.state_port = state_port
        self.dashboard_port = dashboard_port
        self.connect_timeout = connect_timeout
        #: 脚本发送超时，s。默认 50 ms（两个半控制周期）；超时即抛 ``UrError``。
        self.send_timeout = send_timeout
        self._script_sock: socket.socket | None = None
        self._state_sock: socket.socket | None = None
        self._state_buf = bytearray()
        self.sent_scripts = deque(maxlen=200)

    def connect(self) -> None:
        try:
            self._script_sock = socket.create_connection(
                (self.host, self.script_port), timeout=self.connect_timeout
            )
            self._state_sock = socket.create_connection(
                (self.host, self.state_port), timeout=self.connect_timeout
            )
            self._state_sock.setblocking(False)
            # 脚本 socket 必须改成短超时：``create_connection`` 留下的 3 s 会一直生效，
            # 而 UR 在跑阻塞脚本（比如 RG2 的 ``RG2(..., wait=True)``）时不读 socket，
            # 内核发送缓冲一满，20 ms 的控制回调里 ``sendall`` 就会阻塞最长 3 s——
            # 同一执行器里的 ``/car1/arm/stop`` 跟着一起卡死。宁可这一帧发不出去
            # （抛 UrError，上层清目标），也绝不阻塞超过一个控制周期。
            self._script_sock.settimeout(self.send_timeout)
        except OSError as exc:
            self.close()
            raise BackendUnavailable(
                f"连不上 UR {self.host}:{self.script_port}/{self.state_port} —— {exc}"
            ) from exc

    def send_script(self, script: str) -> None:
        if self._script_sock is None:
            raise UrError("script 连接未建立")
        payload = (script.rstrip("\n") + "\n").encode("utf-8")
        try:
            self._script_sock.sendall(payload)
        except OSError as exc:
            raise UrError(f"发 URScript 失败：{exc}") from exc
        self.sent_scripts.append(script)

    def recv_state(self) -> UrState | None:
        """把 30003 的字节流按包长切开，取最新一帧。

        UR 的包是"4 字节长度 + 内容"自描述的，所以必须缓冲拼接，不能假设
        ``recv`` 一次给完整一包。
        """
        if self._state_sock is None:
            return None
        try:
            while True:
                chunk = self._state_sock.recv(4096)
                if not chunk:
                    raise UrError("状态端口被对端关闭")
                self._state_buf.extend(chunk)
        except BlockingIOError:
            pass
        except OSError as exc:
            raise UrError(f"收状态失败：{exc}") from exc

        # 按自述长度切包，只保留最后一包（中间帧对 20 ms 控制没有价值）
        latest: bytes | None = None
        while len(self._state_buf) >= 4:
            size = struct.unpack_from(">i", bytes(self._state_buf), 0)[0]
            if size < MIN_PACKET_LEN or size > 1_000_000:
                raise UrError(f"状态包长度异常：{size} 字节（疑似连错端口）")
            if len(self._state_buf) < size:
                break
            latest = bytes(self._state_buf[:size])
            del self._state_buf[:size]
        return None if latest is None else parse_realtime_packet(latest)

    def dashboard(self, command: str, timeout: float = 2.0) -> str:
        try:
            with socket.create_connection(
                (self.host, self.dashboard_port), timeout=self.connect_timeout
            ) as sock:
                sock.settimeout(timeout)
                sock.sendall((command.rstrip("\n") + "\n").encode("utf-8"))
                data = sock.recv(4096)
        except OSError as exc:
            raise UrError(f"dashboard 命令 {command!r} 失败：{exc}") from exc
        return data.decode("utf-8", errors="replace").strip()

    def close(self) -> None:
        for sock in (self._script_sock, self._state_sock):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
        self._script_sock = None
        self._state_sock = None
        self._state_buf.clear()


# ---------------------------------------------------------------------------
# 回环（不需要硬件）
# ---------------------------------------------------------------------------


class UrLoopbackBackend(UrBackend):
    """假 UR：能收脚本、按限速逼近目标、按 125 Hz 产状态包。

    参数：
        start_q: 初始关节角，rad。
        joint_speed: 逼近目标的最大角速度，rad/s（默认 0.6，与 movej 默认速度一致）。
    重要性等级：B。

    用途：
        - Windows 上跑 ``selftest``，不需要控制柜；
        - 在真正接臂之前验证"任务层 → 驱动 → 脚本"整条链路。
    """

    def __init__(
        self,
        start_q: tuple[float, ...] = (0.0,) * DOF,
        joint_speed: float = DEFAULT_MOVEJ_SPEED,
    ) -> None:
        self.q = list(start_q)
        self.q_target = list(start_q)
        self.qd = [0.0] * DOF
        self.joint_speed = joint_speed
        self._t = 0.0
        self._last_advance = time.monotonic()
        self._tcp = [0.0] * DOF
        self._dashboard_log: list[str] = []
        self._connected = False
        self.sent_scripts = deque(maxlen=200)

    def connect(self) -> None:
        self._connected = True
        self._last_advance = time.monotonic()

    def send_script(self, script: str) -> None:
        if not self._connected:
            raise UrError("回环后端未 connect")
        self.sent_scripts.append(script)
        text = script.strip()
        if text.startswith("servoj(") or text.startswith("movej("):
            target = self._parse_joint_list(text)
            if target is not None:
                self.q_target = list(target)
        elif text.startswith("stopj("):
            self.q_target = list(self.q)
            self.qd = [0.0] * DOF

    @staticmethod
    def _parse_joint_list(text: str) -> tuple[float, ...] | None:
        """从 ``servoj([..], ...)`` / ``movej([..], a=..)`` 里抠出 6 个关节角。"""
        left = text.find("[")
        right = text.find("]")
        if left < 0 or right < 0:
            return None
        parts = [p.strip() for p in text[left + 1:right].split(",")]
        if len(parts) != DOF:
            return None
        try:
            return tuple(float(p) for p in parts)
        except ValueError:
            return None

    def advance(self, dt: float) -> None:
        """推进内部状态：按 joint_speed 逼近目标。重要性等级：B。"""
        if not self._connected:
            return
        self._t += dt
        for i in range(DOF):
            err = self.q_target[i] - self.q[i]
            step = max(-self.joint_speed * dt, min(self.joint_speed * dt, err))
            self.q[i] += step
            self.qd[i] = step / dt if dt > 0 else 0.0

    def _packet(self) -> bytes:
        """按真实布局拼一包（前 1020 字节，长度取 1108）。"""
        size = 1108
        buf = bytearray(size)
        struct.pack_into(">i", buf, 0, size)
        struct.pack_into(">d", buf, OFFSET_TIME, self._t)
        struct.pack_into(">6d", buf, OFFSET_Q_TARGET, *self.q_target)
        struct.pack_into(">6d", buf, OFFSET_Q_ACTUAL, *self.q)
        struct.pack_into(">6d", buf, OFFSET_QD_ACTUAL, *self.qd)
        struct.pack_into(">6d", buf, OFFSET_TOOL_VECTOR, *self._tcp)
        struct.pack_into(">d", buf, OFFSET_DIGITAL_IN, 0.0)
        return bytes(buf)

    def recv_state(self) -> UrState | None:
        now = time.monotonic()
        dt = now - self._last_advance
        self._last_advance = now
        if not self._connected:
            return None
        # 回环里一次调用就推进到一个"控制帧"，等价于 20 ms
        self.advance(max(dt, 0.02))
        return parse_realtime_packet(self._packet())

    def dashboard(self, command: str, timeout: float = 2.0) -> str:
        self._dashboard_log.append(command)
        return f"LOOPBACK: {command}"

    def close(self) -> None:
        self._connected = False

    @property
    def dashboard_log(self) -> list[str]:
        """收到过的 dashboard 命令（自检断言用）。重要性等级：B。"""
        return list(self._dashboard_log)
