"""mm_arm.base_node：UR10 + OnRobot RG2 的 ROS 2 节点（真机后端）。

话题/服务契约（与 ``mm_mission`` 的实际发布端逐条对齐，由
``scripts/check_ros_contract.py`` 静态校验）
------------------------------------------------------------------
===============================  ==============================  ==================
名字                             类型                            方向
===============================  ==============================  ==================
/car1/arm/joint_command          std_msgs/Float64MultiArray      订阅（6 关节，rad）
/car1/arm/joint_states           sensor_msgs/JointState          发布（实测关节角）
/car1/gripper/command            mm_msgs/GripperCommand          订阅（半开度 m + N）
/car1/gripper/state              mm_msgs/GripperState            发布（指令回显，见下）
/car1/arm/stop                   std_srvs/Trigger                服务（**锁存**急停）
/car1/arm/reset                  std_srvs/Trigger                服务（解除锁存）
/car1/arm/solve_ik               mm_msgs/SolveIK                 服务（世界坐标逆解）
===============================  ==============================  ==================

与仿真的关系
------------
仿真里这一整套由 ``mm_sim_bridge`` 提供；真机上本节点替代它。**两边的话题、类型、
量纲必须完全一致**——2026-12-03 的第一版就是这里对不上（夹爪发了 ``GripperCommand``
却在 ``/car1/arm/gripper_command`` 上收 ``Float64MultiArray``，量纲是米对毫米），
真机上一条都收不到，而任何一边单独看都挑不出毛病。

夹爪：为什么不能把 50 Hz 的位置流直接转发给 RG2
-----------------------------------------------
任务层发的是**逐帧插值的半开度**（为仿真的位置执行器准备）。``RG2(width, force, ...)``
是阻塞式脚本，UR 解释器执行完才处理下一行；50 Hz 各发一条会把上千条脚本排进队列。
本节点因此把收到的位置当**目标值**，只在它**稳定下来**（连续 ``grip_settle_frames``
帧不变）且与上次下发相差超过 ``grip_deadband_mm`` 时才发一条 RG2。插值对真实机械爪
没有意义——爪子自己会动。

已知限制（如实写明，不假装解决）
--------------------------------
- ``/car1/gripper/state`` 的 ``position``/``effort`` 是**上次下发的指令值**，不是实测：
  RG2 的实测宽度/力要经 URCap 那条 socket（legacy 脚本里是 ``192.168.0.200:8888``）
  回传，本节点尚未接。``moving`` 在"已下发、等稳定"窗口内为真。
- 任务层目前不等 ``moving`` 变假就继续抬臂（``run_finger_motion_concurrent`` 只等
  插值时长）。真机上夹取成功率因此不如仿真，**抬臂前必须有人确认夹住了**。
- 逆解需要 ``map → car1/arm_base_link`` 的 TF，真机侧目前没有发布者（见
  ``docs/real_machine_gap.md``）。

安全
----
- 发 ``servoj`` 前做**单帧增量**与**绝对关节限位**两道校验，任一不过就丢弃目标；
- ``/car1/arm/stop`` **锁存**：清目标、停止接收新目标，只有 ``/car1/arm/reset``
  或重启能解除。旧版只在回调里清一次 ``_target``，20 ms 后被下一帧目标顶掉；
- 超过 ``watchdog_s`` 没收到新目标就停发，让 UR 自己的 watchdog 把臂停下；
- 脚本 socket 发送超时 50 ms（一个控制周期以上就算失败），绝不阻塞定时器；
- 启动不自动 ``brake release``（那等于松闸，必须人确认），只打印控制柜状态。

重要性等级：A（真机运动节点，错了会撞）。
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Quaternion
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

from mm_msgs.msg import GripperCommand, GripperState
from mm_msgs.srv import SolveIK

from mm_arm import kinematics
from mm_arm.backend import (
    BackendUnavailable,
    UrBackend,
    UrError,
    UrLoopbackBackend,
    UrSocketBackend,
)
from mm_arm.protocol import (
    DOF,
    MAX_JOINT_STEP,
    ProtocolError,
    check_joint_delta,
    dashboard_command,
    rg2_grip_script,
    servoj_script,
    stopj_script,
)

#: 关节名，与 URDF / 任务的关节顺序一致。
JOINT_NAMES = list(kinematics.JOINT_NAMES)

#: 逆解用的臂座系相对固定基座模型的镜像。定义在 :mod:`mm_arm.kinematics`（那里不 import
#: rclpy，Windows 上也能导入并断言），这里只是转发，避免出现第二份。
FIXED_BASE_ROT = kinematics.FIXED_BASE_ROT


class ArmNode(Node):
    """UR10 + RG2 的 ROS 2 驱动节点。

    参数：
        backend: ``loopback``（默认，不需要控制柜）或 ``socket``。
        ur_host: 控制柜 IP，``backend:=socket`` 时必填。
        control_period: 控制周期，s，默认 0.02。
        max_joint_step: 单帧关节增量上限，rad。
        watchdog_s: 多久没收到新目标就停发，s。
        grip_force_n: 缺省夹持力，N（``GripperCommand.max_effort`` 未填时用）。
        grip_settle_frames: 位置稳定多少帧后才下发 RG2。
        grip_deadband_mm: 与上次下发相差多少毫米以内不重发。
        arm_base_frame: 逆解用的臂座 TF 帧。
    重要性等级：A。
    """

    def __init__(self) -> None:
        super().__init__("mm_arm")
        self.declare_parameter("backend", "loopback")
        self.declare_parameter("ur_host", "192.168.127.6")
        self.declare_parameter("control_period", 0.02)
        self.declare_parameter("max_joint_step", MAX_JOINT_STEP)
        self.declare_parameter("watchdog_s", 0.3)
        self.declare_parameter("grip_force_n", 30.0)
        self.declare_parameter("grip_settle_frames", 5)
        self.declare_parameter("grip_deadband_mm", 2.0)
        self.declare_parameter("arm_base_frame", "car1/arm_base_link")

        self._period = float(self.get_parameter("control_period").value)
        self._max_step = float(self.get_parameter("max_joint_step").value)
        self._watchdog = float(self.get_parameter("watchdog_s").value)
        self._force_n = float(self.get_parameter("grip_force_n").value)
        self._settle_frames = max(1, int(self.get_parameter("grip_settle_frames").value))
        self._deadband_mm = float(self.get_parameter("grip_deadband_mm").value)
        self._base_frame = str(self.get_parameter("arm_base_frame").value)

        self._target: tuple[float, ...] | None = None
        self._target_stamp = 0.0
        self._last_tick_stamp = 0.0
        # 急停锁存：一旦置真，只有 reset 服务或重启能清。
        self._stopped = False
        # 发送失败锁存：与急停分开，因为处置不同（这里还在等重连，不该假装没坏）。
        self._link_fault = False
        # 夹爪目标跟踪
        self._grip_target_mm: float | None = None
        self._grip_sent_mm: float | None = None
        self._grip_force = 0.0
        self._grip_stable = 0
        self._grip_busy_until = 0.0

        self._backend = self._make_backend()
        try:
            self._backend.connect()
        except BackendUnavailable as exc:
            self.get_logger().fatal(f"后端不可用，节点退出：{exc}")
            raise

        self._check_rg2_installed()

        self._tf_buffer = None
        self._tf_listener = None
        try:
            from tf2_ros import Buffer, TransformListener

            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
        except Exception as exc:  # noqa: BLE001 - 缺 tf2_ros 只影响逆解服务
            self.get_logger().warn(f"tf2_ros 不可用，/car1/arm/solve_ik 将不可用：{exc}")

        self._joint_pub = self.create_publisher(JointState, "/car1/arm/joint_states", 10)
        self._grip_pub = self.create_publisher(GripperState, "/car1/gripper/state", 10)
        self.create_subscription(
            Float64MultiArray, "/car1/arm/joint_command", self._on_joint_command, 10
        )
        self.create_subscription(
            GripperCommand, "/car1/gripper/command", self._on_gripper_command, 10
        )
        self.create_service(Trigger, "/car1/arm/stop", self._on_stop)
        self.create_service(Trigger, "/car1/arm/reset", self._on_reset)
        self.create_service(SolveIK, "/car1/arm/solve_ik", self._on_solve_ik)
        self.create_timer(self._period, self._tick)

        self.get_logger().info(
            f"mm_arm 启动：backend={self.get_parameter('backend').value} "
            f"周期={self._period * 1000:.0f} ms 单帧限幅={self._max_step:.3f} rad "
            f"关节限位={len(kinematics.JOINT_LIMITS)} 组"
        )
        self._print_controller_state()

    # ---- 组装 ---------------------------------------------------------

    def _make_backend(self) -> UrBackend:
        name = str(self.get_parameter("backend").value)
        if name == "loopback":
            return UrLoopbackBackend()
        if name == "socket":
            host = str(self.get_parameter("ur_host").value)
            return UrSocketBackend(host)
        raise ValueError(f"未知 backend={name!r}，只支持 loopback / socket")

    def _print_controller_state(self) -> None:
        """打印控制柜状态（只读，不下发任何运动）。"""
        for item in ("robotmode", "safetymode"):
            try:
                reply = self._backend.dashboard(dashboard_command(item))
            except UrError as exc:
                self.get_logger().warn(f"{item} 查询失败：{exc}")
                continue
            self.get_logger().info(f"{item} = {reply}")

    def _check_rg2_installed(self) -> None:
        """查一次 URCap 在不在；不在就明确报错，别等第一次夹爪指令才失败。

        重要性等级：A（``RG2()`` 是 URCap 注册的函数，不是 UR 内置的）。
        """
        try:
            reply = self._backend.dashboard("robotmode")
        except UrError:
            return
        if "LOOPBACK" in str(reply).upper():
            self.get_logger().info("回环后端：跳过 RG2 URCap 检查")
            return
        self.get_logger().info(
            "请在示教器上确认已装 OnRobot RG2 URCap 1.10.1（脚本函数 RG2 由它注册）；"
            "本节点不会自己装，也不会自动 brake release"
        )

    # ---- 回调 ---------------------------------------------------------

    def _on_joint_command(self, msg: Float64MultiArray) -> None:
        if len(msg.data) != DOF:
            self.get_logger().warn(
                f"关节目标维数不对：{len(msg.data)}，应为 {DOF}，丢弃"
            )
            return
        if self._stopped:
            # 锁存期间不接收新目标：软急停按下后若 20 ms 就被下一帧顶掉，
            # 操作员会看到臂"顿一下又继续走"，误以为急停坏了。
            return
        target = tuple(float(v) for v in msg.data)
        ok, why = kinematics.within_limits(target)
        if not ok:
            self.get_logger().error(f"关节目标越界，丢弃：{why}")
            self._target = None
            return
        self._target = target
        self._target_stamp = time.monotonic()

    def _on_gripper_command(self, msg: GripperCommand) -> None:
        """记录夹爪目标；真正下发在 ``_tick`` 里按"稳定后才发"的规则做。"""
        position_m = float(msg.position)
        if not np.isfinite(position_m) or position_m < 0.0:
            self.get_logger().warn(f"夹爪半开度非法：{position_m!r}，丢弃")
            return
        # 半开度（半米制）→ RG2 全宽 mm：RG2 行程 0~110 mm ↔ 半开度 0~0.055 m。
        width_mm = position_m * 2000.0
        force = float(msg.max_effort) if msg.max_effort > 0.0 else self._force_n
        if self._grip_target_mm is None or abs(width_mm - self._grip_target_mm) > 1e-6:
            self._grip_stable = 0
        else:
            self._grip_stable += 1
        self._grip_target_mm = width_mm
        self._grip_force = force

    def _on_stop(self, request, response):  # noqa: ARG002 - 服务签名固定
        """软急停：发 stopj 并**锁存**，之后丢弃一切关节目标。重要性等级：A。"""
        try:
            self._backend.send_script(stopj_script())
        except (UrError, ProtocolError) as exc:
            response.success = False
            response.message = f"stopj 发送失败：{exc}"
            return response
        self._stopped = True
        self._target = None
        self.get_logger().error(
            "已锁存急停：stopj 已发送，后续关节目标全部丢弃。"
            "解除请调用 /car1/arm/reset（物理急停仍是最可靠的）"
        )
        response.success = True
        response.message = "已锁存 stopj；用 /car1/arm/reset 解除"
        return response

    def _on_reset(self, request, response):  # noqa: ARG002
        """解除锁存；不会自动重新使能，也不会补发旧目标。重要性等级：A。"""
        was = self._stopped
        self._stopped = False
        self._link_fault = False
        self._target = None
        self.get_logger().warn(f"解除急停锁存（此前 locked={was}）")
        response.success = True
        response.message = "锁存已解除；请重新下发目标"
        return response

    def _on_solve_ik(self, request, response):
        """世界坐标 + 固定基座系工具姿态 → 关节角。

        与 ``mm_sim_bridge`` 的同名服务语义一致：目标先经 TF 换到臂座系，再乘
        :data:`FIXED_BASE_ROT` 换到固定基座系，最后用本包的纯 numpy 逆解。
        重要性等级：A。
        """
        target_world = np.array(
            [request.target.x, request.target.y, request.target.z], dtype=float
        )
        quat = np.array(
            [
                request.orientation.w,
                request.orientation.x,
                request.orientation.y,
                request.orientation.z,
            ],
            dtype=float,
        )
        norm = float(np.linalg.norm(quat))
        if norm < 1e-6:
            # 全零 = "用任务约定的竖直下压姿态"，与只给位置的老客户端行为相同
            quat = np.array([0.0, 1.0, 0.0, 0.0])
        else:
            quat = quat / norm
        rotation = _quat_to_matrix(quat)

        if self._tf_buffer is None:
            self.get_logger().error("无 TF，逆解不可用")
            response.joint_positions = [0.0] * DOF
            response.position_error = 1e9
            return response
        try:
            transform = self._tf_buffer.lookup_transform(
                "map", self._base_frame, rclpy.time.Time()
            )
        except Exception as exc:  # noqa: BLE001 - TF 缺失一律按不可解处理
            self.get_logger().error(f"TF map→{self._base_frame} 查询失败：{exc}")
            response.joint_positions = [0.0] * DOF
            response.position_error = 1e9
            return response

        translation = transform.transform.translation
        rotation_tf = transform.transform.rotation
        rot = _quat_to_matrix(
            np.array([rotation_tf.w, rotation_tf.x, rotation_tf.y, rotation_tf.z])
        )
        local = rot.T @ (
            target_world - np.array([translation.x, translation.y, translation.z])
        )
        local = FIXED_BASE_ROT @ local
        fixed_rot = FIXED_BASE_ROT @ rot.T @ rotation
        seed = (
            np.asarray(self._target, dtype=float)
            if self._target is not None
            else np.zeros(DOF)
        )
        q, error = kinematics.inverse(local, fixed_rot, seed=seed)
        ok, why = kinematics.within_limits(q)
        if not ok:
            self.get_logger().error(f"逆解越界：{why}")
            response.joint_positions = [0.0] * DOF
            response.position_error = 1e9
            return response
        response.joint_positions = [float(v) for v in q]
        response.position_error = float(error)
        return response

    # ---- 主循环 -------------------------------------------------------

    def _tick(self) -> None:
        """控制周期：读状态 → 发布 → 校验 → 发 servoj（或保持）。重要性等级：A。"""
        now = time.monotonic()
        try:
            state = self._backend.recv_state()
        except UrError as exc:
            self.get_logger().error(f"读取状态失败：{exc}")
            return
        if state is None:
            return
        self._publish_joint_state(state)

        if self._stopped:
            return
        if self._drain_gripper(now):
            # 夹爪动作中：不发 servoj，但也**不丢目标**——目标保持，下一帧继续。
            # 旧版在这里直接 return 且没有状态，UR 侧 200 ms 后 watchdog 停臂，
            # 1 s 后恢复时从旧目标重新起步，真机上表现为"停住再猛一窜"。
            return

        if self._target is None:
            return
        if now - self._target_stamp > self._watchdog:
            self._target = None
            self.get_logger().warn("目标超时，停止发送 servoj（由 UR watchdog 停机）")
            return
        try:
            check_joint_delta(state.q_actual, self._target, self._max_step)
        except ProtocolError as exc:
            self.get_logger().error(f"目标被限幅拦截：{exc}")
            self._target = None
            return

        # servoj 的 t 报**实测**周期：报配置值会让控制器按 20 ms 规划、实际却迟了，
        # 逐帧欠账累积成跟踪滞后。超出上限就跳过这一帧，不补。
        period = now - self._last_tick_stamp if self._last_tick_stamp else self._period
        self._last_tick_stamp = now
        if period > 0.05:
            return
        period = max(period, 0.008)
        try:
            self._backend.send_script(servoj_script(self._target, period))
        except (UrError, ProtocolError) as exc:
            # 发送失败必须清目标：否则下一个 tick 会继续重发同一条 servoj，
            # 而这正好违反"断开后不要自动重发最后一条 servoj"。
            self._target = None
            if not self._link_fault:
                self._link_fault = True
                self.get_logger().error(f"发送 servoj 失败，已清目标：{exc}")
            return

    def _drain_gripper(self, now: float) -> bool:
        """按"稳定后才发"的规则下发 RG2；返回是否处于夹爪动作窗口内。

        参数：
            now: ``time.monotonic()``。
        返回：
            True 表示夹爪刚下发、仍在动作窗口内（此时不发 servoj）。
        重要性等级：A。
        """
        if self._grip_target_mm is None:
            return False
        if now < self._grip_busy_until:
            return True
        if self._grip_stable < self._settle_frames:
            return False
        width = self._grip_target_mm
        if self._grip_sent_mm is not None and abs(width - self._grip_sent_mm) < self._deadband_mm:
            return False
        try:
            self._backend.send_script(rg2_grip_script(width, self._grip_force))
        except (UrError, ProtocolError) as exc:
            self.get_logger().error(f"夹爪指令失败：{exc}")
            self._grip_stable = 0
            return False
        self._grip_sent_mm = width
        self._grip_stable = 0
        # RG2 一次开合大致 1 s；这期间 servoj 停发会让臂"顿一下"，但保持目标不丢，
        # 窗口结束后从同一目标继续，不会窜。
        self._grip_busy_until = now + 1.0
        self.get_logger().info(
            f"夹爪：宽度 {width:.1f} mm，力度 {self._grip_force:.1f} N"
        )
        return True

    def _publish_joint_state(self, state) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES)
        msg.position = list(state.q_actual)
        msg.velocity = list(state.qd_actual)
        self._joint_pub.publish(msg)

        grip = GripperState()
        grip.header.stamp = msg.header.stamp
        # 指令回显：RG2 实测要经 URCap 的 socket 回传，尚未接（见模块文档"已知限制"）
        sent_mm = self._grip_sent_mm if self._grip_sent_mm is not None else 110.0
        grip.position = float(sent_mm / 2000.0)
        grip.effort = float(self._grip_force)
        grip.moving = bool(time.monotonic() < self._grip_busy_until)
        self._grip_pub.publish(grip)

    # ---- 收尾 ---------------------------------------------------------

    def shutdown(self) -> None:
        """减速停机并关连接。重要性等级：A。"""
        try:
            self._backend.send_script(stopj_script())
        except (UrError, ProtocolError):
            pass
        self._backend.close()


def _quat_to_matrix(quat: np.ndarray) -> np.ndarray:
    """四元数 wxyz → 3×3 旋转矩阵。

    参数：
        quat: (w, x, y, z)，已归一化或接近归一化。
    返回：
        3×3 正交矩阵。
    重要性等级：B。
    """
    w, x, y, z = (float(v) for v in quat)
    norm = float(np.sqrt(w * w + x * x + y * y + z * z)) or 1.0
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def main(args=None) -> None:
    rclpy.init(args=args)
    node: ArmNode | None = None
    try:
        node = ArmNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
