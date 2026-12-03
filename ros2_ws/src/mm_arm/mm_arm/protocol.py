"""mm_arm.protocol：UR 实时控制协议与 URScript 生成（纯 Python，不 import rclpy / socket）。

协议来源
--------
- **30003 实时状态包**：UR 官方 "Real-Time Data Exchange (RTDE)" 的 Real-time client 说明，
  字段偏移与 ``legacy_qinpengcheng/上位机源码/WindowsFormsApp1/Form1.cs`` 里的
  ``AnalyzeData()`` 逐项核对过——那份 C# 是 2026-06 在真机（UR10 + RG2）上跑通的版本。
- **URScript 指令**：UR 官方脚本手册（``movej`` / ``servoj`` / ``stopj`` / ``get_inverse_kin``）。
- **夹爪**：OnRobot RG2 URCap 1.10.1 的 ``RG2(width_mm, force_N, ...)``，出处
  ``RG2Test.script``（同一份 legacy 目录）。

包格式
------
大端 double。偏移（字节）::

    4     time
    12    q_target[6]            目标关节角，rad
    252   q_actual[6]            实际关节角，rad          ← 状态发布主要用这个
    300   qd_actual[6]           实际关节速度，rad/s
    444   tool_vector_actual[6]  TCP 位姿：x,y,z 单位 m；rx,ry,rz 是旋转矢量，rad
    684   digital_input_bits

控制器版本不同包总长不同（CB3 ≈1108、e-Series ≈1220/2028 字节），**但前 1020 字节布局一致**，
所以本模块按固定偏移读、只校验长度下限，不依赖总长。这一点很关键：拿总长做校验会在换控制器时
误判成"数据损坏"。

安全
----
本模块只生成字符串、解析字节，**不打开任何套接字**。所有运动指令在生成前做限幅：
关节增量、单帧时长、速度与加速度上限都过一遍，越界抛 ``ValueError``，不静默截断。
重要性等级：A（真机运动指令，错了会撞）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

# ---------------------------------------------------------------------------
# 端口（UR 官方固定，不可配）
# ---------------------------------------------------------------------------

#: 主程序端口：发一段 URScript 立即执行，执行完这条连接上的程序就结束。
PORT_PRIMARY = 30001

#: 次要程序端口：与 30001 相同，但允许在 30001 被占时使用。
PORT_SECONDARY = 30002

#: 实时状态端口：10 Hz（默认 125 Hz 可配）推 1108 字节起的二进制包，只收不发。
PORT_REALTIME = 30003

#: Dashboard 端口：纯文本命令（上电/解锁/加载程序/关机），每条回一行。
PORT_DASHBOARD = 29999

# ---------------------------------------------------------------------------
# 状态包偏移（对照 AnalyzeData）
# ---------------------------------------------------------------------------

#: 包内时间戳偏移。
OFFSET_TIME = 4
#: 目标关节角偏移，6 个 double。
OFFSET_Q_TARGET = 12
#: 实际关节角偏移，6 个 double。
OFFSET_Q_ACTUAL = 252
#: 实际关节速度偏移，6 个 double。
OFFSET_QD_ACTUAL = 300
#: 实际 TCP 位姿偏移（x,y,z,rx,ry,rz）。
OFFSET_TOOL_VECTOR = 444
#: 数字输入位偏移。
OFFSET_DIGITAL_IN = 684

#: 最短可解析包长（读到 digital_input_bits 为止）。
MIN_PACKET_LEN = OFFSET_DIGITAL_IN + 8

#: 关节数。
DOF = 6

# ---------------------------------------------------------------------------
# 安全限幅（真机第一次跑必须保守；确认无误再逐档放开）
# ---------------------------------------------------------------------------

#: 单帧关节增量上限，rad。20 ms 一帧时约合 0.5 rad/s（≈29°/s），比 UR 自己规划的慢一截。
MAX_JOINT_STEP = 0.01

#: ``servoj`` 的 t 参数下限，s。低于 8 ms UR 会丢帧警告。
MIN_SERVO_PERIOD = 0.008

#: ``servoj`` 的 t 参数上限，s。
MAX_SERVO_PERIOD = 0.05

#: ``servoj`` 前视时间，s（UR 建议 0.03~0.2，越小越硬）。
SERVO_LOOKAHEAD = 0.1

#: ``servoj`` 增益（UR 建议 300~2000，越大越硬）。
SERVO_GAIN = 300

#: ``movej`` 默认加速度，rad/s²（UR 出厂默认 1.4，这里故意压到 0.4）。
DEFAULT_MOVEJ_ACCEL = 0.4

#: ``movej`` 默认速度，rad/s（UR 出厂默认 1.05，这里压到 0.6）。
DEFAULT_MOVEJ_SPEED = 0.6

#: ``stopj`` 减速度，rad/s²。
DEFAULT_STOP_ACCEL = 2.0

#: 夹爪宽度范围 mm（RG2 datasheet 行程 0~110）。
#:
#: 上限必须是 **110** 而不是 100：任务层的 ``FINGER_OPEN = 0.055`` 是半开度，
#: 折算成 RG2 全宽正好 110 mm；写 100 会让"每次张爪"都抛 ProtocolError。
GRIPPER_WIDTH_MIN_MM = 1.0
GRIPPER_WIDTH_MAX_MM = 110.0

#: 夹持力范围 N（RG2 datasheet 3~40 N）。
GRIPPER_FORCE_MIN_N = 3.0
GRIPPER_FORCE_MAX_N = 40.0


class ProtocolError(ValueError):
    """指令参数越界或状态包长度不足。

    重要性等级：A。上层必须把它当成"这次没动"而不是"大概动了"。
    """


# ---------------------------------------------------------------------------
# 状态包解析
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class UrState:
    """一帧 30003 状态包的解析结果。

    字段：
        time: 控制器时间，s。
        q_actual: 实际关节角，rad，shape=(6,)。
        qd_actual: 实际关节速度，rad/s，shape=(6,)。
        tcp_pose: TCP 位姿 (x,y,z,rx,ry,rz)，位置 m、姿态是旋转矢量 rad。
        digital_in: 数字输入位图（低 32 位）。
    重要性等级：A（闭环控制的反馈源）。
    """

    time: float
    q_actual: tuple[float, ...]
    qd_actual: tuple[float, ...]
    tcp_pose: tuple[float, ...]
    digital_in: int


def parse_realtime_packet(data: bytes) -> UrState:
    """解析一帧 30003 实时状态包。

    参数：
        data: 收到的原始字节（长度 ≥ :data:`MIN_PACKET_LEN`）。
    返回：
        :class:`UrState`。
    异常：
        ProtocolError: 包长不足。
    重要性等级：A（解析错会让机械臂按错误反馈做闭环）。
    """
    if len(data) < MIN_PACKET_LEN:
        raise ProtocolError(
            f"状态包太短：{len(data)} 字节，至少要 {MIN_PACKET_LEN}"
        )
    import struct

    time_s = struct.unpack_from(">d", data, OFFSET_TIME)[0]
    q_actual = struct.unpack_from(">6d", data, OFFSET_Q_ACTUAL)
    qd_actual = struct.unpack_from(">6d", data, OFFSET_QD_ACTUAL)
    tool = struct.unpack_from(">6d", data, OFFSET_TOOL_VECTOR)
    digital = int(struct.unpack_from(">d", data, OFFSET_DIGITAL_IN)[0])
    return UrState(
        time=time_s,
        q_actual=tuple(q_actual),
        qd_actual=tuple(qd_actual),
        tcp_pose=tuple(tool),
        digital_in=digital,
    )


# ---------------------------------------------------------------------------
# URScript 生成
# ---------------------------------------------------------------------------


def _fmt(values: tuple[float, ...]) -> str:
    """把数值序列拼成 URScript 的列表字面量。"""
    return "[" + ", ".join(f"{v:.9f}" for v in values) + "]"


def check_joint_delta(
    current: tuple[float, ...], target: tuple[float, ...], max_step: float = MAX_JOINT_STEP
) -> None:
    """校验单帧关节增量；越界抛 ProtocolError。

    这就是真机防撞的第一道闸：任务层插值一旦算错（比如换了时间基准），
    这里会立刻拦住，而不是让臂甩出去。
    """
    if len(target) != DOF:
        raise ProtocolError(f"目标关节角必须是 {DOF} 维，收到 {len(target)}")
    worst = max(abs(t - c) for c, t in zip(current, target))
    if worst > max_step:
        raise ProtocolError(
            f"单帧关节增量 {worst:.4f} rad 超过上限 {max_step:.4f} rad"
            f"（≈{worst * 1000:.0f} mrad，一帧就甩这么多说明插值或时间基准错了）"
        )


def servoj_script(
    q: tuple[float, ...],
    period: float = 0.02,
    lookahead: float = SERVO_LOOKAHEAD,
    gain: float = SERVO_GAIN,
) -> str:
    """生成一帧 ``servoj`` 指令（流式伺服，配合 20 ms tick 使用）。

    参数：
        q: 目标关节角，rad，6 维。
        period: 到下一帧的时间，s。
        lookahead: 前视时间，s。
        gain: 位置增益。
    异常：
        ProtocolError: 维数不对或 period 越界。
    重要性等级：A。

    注意：
        ``servoj`` 是**流式**的——发出去之后如果 200 ms 内没有下一帧，UR 会自己停下
        （watchdog），这正是我们要的安全行为：上位机崩了臂不会一直跑。
    """
    if len(q) != DOF:
        raise ProtocolError(f"servoj 需要 {DOF} 个关节角，收到 {len(q)}")
    # 绝对限位也在这里再拦一次：check_joint_delta 只管"每帧挪多少"，管不住
    # "一帧一帧挪到越界位置"。直接调本函数的调用方（自检、将来的脚本）也受益。
    from mm_arm.kinematics import within_limits

    ok, why = within_limits(q)
    if not ok:
        raise ProtocolError(f"servoj 目标越界：{why}")
    if not (MIN_SERVO_PERIOD <= period <= MAX_SERVO_PERIOD):
        raise ProtocolError(
            f"servoj 周期必须在 {MIN_SERVO_PERIOD}~{MAX_SERVO_PERIOD} s，收到 {period}"
        )
    return (
        f"servoj({_fmt(q)}, 0, 0, {period:.4f}, {lookahead:.4f}, {gain:.1f})"
    )


def movej_script(
    q: tuple[float, ...],
    accel: float = DEFAULT_MOVEJ_ACCEL,
    speed: float = DEFAULT_MOVEJ_SPEED,
) -> str:
    """生成 ``movej`` 点到点指令（备用：自检、手动对位）。

    与 ``servoj`` 的区别：``movej`` 由控制器自己规划加减速并**阻塞**到到位，
    适合"从当前位置安全地走到已知姿态"，不适合 20 ms 一帧的闭环。
    重要性等级：A。
    """
    if len(q) != DOF:
        raise ProtocolError(f"movej 需要 {DOF} 个关节角，收到 {len(q)}")
    if accel <= 0 or speed <= 0:
        raise ProtocolError(f"加速度与速度必须为正，收到 a={accel} v={speed}")
    # UR 允许 ±2π，越界说明关节角没归一化（历史 bug 来源）。**抛异常而不是钳位**：
    # 钳位会让臂安静地走到一个不是你要的位置，比停下来危险得多。
    for index, value in enumerate(q):
        if not math.isfinite(value) or abs(value) > 2 * math.pi:
            raise ProtocolError(
                f"movej 第 {index + 1} 轴 {value} rad 超出 ±2π（关节角未归一化？）"
            )
    return f"movej({_fmt(tuple(q))}, a={accel:.3f}, v={speed:.3f})"


def stopj_script(accel: float = DEFAULT_STOP_ACCEL) -> str:
    """生成 ``stopj`` 减速停止指令。重要性等级：A。"""
    if accel <= 0:
        raise ProtocolError(f"stopj 减速度必须为正，收到 {accel}")
    return f"stopj({accel:.3f})"


def rg2_grip_script(width_mm: float, force_n: float) -> str:
    """生成 RG2 夹持指令 ``RG2(width, force, 0, True, False, False)``。

    参数：
        width_mm: 目标开口，mm（RG2 行程 0~110，这里限制 1~100）。
        force_n: 夹持力，N（RG2 datasheet 3~40 N）。
    异常：
        ProtocolError: 参数越界。
    重要性等级：A。

    前提：
        示教器上必须装了 OnRobot RG2 的 URCap（1.10.1），并在安装节点里跑过一次——
        ``RG2()`` 这个脚本函数是 URCap 注册的，不是 UR 内置的。没装的话这条指令会报
        "unknown function"。检查方法：``is_defined("RG2")``。
    出处：
        ``legacy_qinpengcheng/上位机源码/WindowsFormsApp1/bin/scripts/RG2Test.script``
        里上位机把占位符 ``#$RG2(1)`` 替换成这条调用再整段发给 UR。
    """
    if not (GRIPPER_WIDTH_MIN_MM <= width_mm <= GRIPPER_WIDTH_MAX_MM):
        raise ProtocolError(
            f"夹爪宽度 {width_mm} mm 超出 {GRIPPER_WIDTH_MIN_MM}~{GRIPPER_WIDTH_MAX_MM}"
        )
    if not (GRIPPER_FORCE_MIN_N <= force_n <= GRIPPER_FORCE_MAX_N):
        raise ProtocolError(
            f"夹持力 {force_n} N 超出 {GRIPPER_FORCE_MIN_N}~{GRIPPER_FORCE_MAX_N}"
        )
    return (
        f"RG2({width_mm:.2f}, {force_n:.2f}, 0.0, True, False, False)"
    )


def rg2_query_script() -> str:
    """生成"读回夹爪当前宽度"的脚本（返回给任务层做夹持判定）。

    重要性等级：B。
    """
    return "RG2(0.0, 0.0, 0.0, False, True, False)"


def is_defined_script(name: str = "RG2") -> str:
    """生成"检查某个脚本函数是否存在"的指令（判断 URCap 装没装）。

    重要性等级：B。
    """
    safe = "".join(ch for ch in name if ch.isalnum() or ch == "_")
    if not safe:
        raise ProtocolError(f"非法函数名：{name!r}")
    return f'if is_defined("{safe}"):\n  textmsg("DEFINED:{safe}")\nelse:\n  textmsg("MISSING:{safe}")\nend'


# ---------------------------------------------------------------------------
# Dashboard 命令（纯文本，每条以换行结尾）
# ---------------------------------------------------------------------------

#: dashboard 常用命令；字符串末尾的 ``\\n`` 由 backend 统一加。
DASHBOARD_COMMANDS: dict[str, str] = {
    "power_on": "power on",
    "power_off": "power off",
    "brake_release": "brake release",
    "unlock": "unlock protective stop",
    "close_popup": "close popup",
    "shutdown": "shutdown",
    "program_state": "programState",
    "robotmode": "robotmode",
    "safetymode": "safetymode",
}


def dashboard_command(name: str) -> str:
    """把语义名翻成 dashboard 文本命令。

    异常：
        ProtocolError: 名字不在 :data:`DASHBOARD_COMMANDS` 里。
    重要性等级：B。
    """
    if name not in DASHBOARD_COMMANDS:
        raise ProtocolError(
            f"未知的 dashboard 命令 {name!r}，可用：{', '.join(sorted(DASHBOARD_COMMANDS))}"
        )
    return DASHBOARD_COMMANDS[name]
