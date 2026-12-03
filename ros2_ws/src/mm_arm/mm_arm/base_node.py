"""mm_arm.base_node：UR10 + OnRobot RG2 的 ROS 2 节点（真机后端）。

话题/服务契约（与 ``mm_mission`` 的 ``RosArm`` 对齐）
----------------------------------------------------
===============  ==============================  ==========
名字             类型                            方向
===============  ==============================  ==========
/car1/arm/joint_command   std_msgs/Float64MultiArray   订阅（6 个关节目标，rad）
/car1/arm/joint_states    sensor_msgs/JointState       发布（实测关节角）
/car1/arm/gripper_command std_msgs/Float64MultiArray   订阅（[宽度 mm, 力度 N]）
/car1/arm/stop            std_srvs/Trigger             服务（减速停止）
===============  ==============================  ==========

和仿真的区别
------------
仿真里这一整套由 ``mm_sim.sim_bridge`` 提供；真机上本节点替代它。两者对任务层
完全等价——所以 ``mm_mission`` 一行都不用改，只换 launch。

安全
----
- 发 ``servoj`` 前做**单帧增量校验**（``protocol.check_joint_delta``），插值或时间基准
  一旦错，这里拦住而不是让臂甩出去；
- 超过 ``watchdog_s`` 没收到新目标就**停发**，让 UR 自己的 watchdog 把臂停下；
- 启动不自动 ``brake release``（那等于松闸，必须人确认），只打印控制柜状态。

重要性等级：A（真机运动节点，错了会撞）。
"""

from __future__ import annotations

import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

from mm_arm.backend import (
    BackendUnavailable,
    UrBackend,
    UrError,
    UrLoopbackBackend,
    UrSocketBackend,
)
from mm_arm.protocol import (
    DEFAULT_MOVEJ_ACCEL,
    DEFAULT_MOVEJ_SPEED,
    DOF,
    MAX_JOINT_STEP,
    ProtocolError,
    check_joint_delta,
    dashboard_command,
    movej_script,
    rg2_grip_script,
    servoj_script,
    stopj_script,
)

#: 关节名，与 URDF / 任务的关节顺序一致。
JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


class ArmNode(Node):
    """UR10 + RG2 的 ROS 2 驱动节点。

    参数：
        backend: ``loopback``（默认，不需要控制柜）或 ``socket``。
        ur_host: 控制柜 IP，``backend:=socket`` 时必填。
        control_period: 控制周期，s，默认 0.02。
        max_joint_step: 单帧关节增量上限，rad。
        watchdog_s: 多久没收到新目标就停发，s。
        grip_width_mm / grip_force_n: 默认夹持参数。
    重要性等级：A。
    """

    def __init__(self) -> None:
        super().__init__("mm_arm")
        self.declare_parameter("backend", "loopback")
        self.declare_parameter("ur_host", "192.168.127.10")
        self.declare_parameter("control_period", 0.02)
        self.declare_parameter("max_joint_step", MAX_JOINT_STEP)
        self.declare_parameter("watchdog_s", 0.3)
        self.declare_parameter("grip_width_mm", 40.0)
        self.declare_parameter("grip_force_n", 20.0)

        self._period = float(self.get_parameter("control_period").value)
        self._max_step = float(self.get_parameter("max_joint_step").value)
        self._watchdog = float(self.get_parameter("watchdog_s").value)

        self._target: tuple[float, ...] | None = None
        self._target_stamp = 0.0
        self._last_q: tuple[float, ...] | None = None
        self._grip_lock = threading.Lock()
        self._gripping = False

        self._backend = self._make_backend()
        try:
            self._backend.connect()
        except BackendUnavailable as exc:
            self.get_logger().fatal(f"后端不可用，节点退出：{exc}")
            raise

        self._joint_pub = self.create_publisher(JointState, "/car1/arm/joint_states", 10)
        self.create_subscription(
            Float64MultiArray, "/car1/arm/joint_command", self._on_joint_command, 10
        )
        self.create_subscription(
            Float64MultiArray, "/car1/arm/gripper_command", self._on_gripper_command, 10
        )
        self.create_service(Trigger, "/car1/arm/stop", self._on_stop)
        self.create_timer(self._period, self._tick)

        self.get_logger().info(
            f"mm_arm 启动：backend={self.get_parameter('backend').value} "
            f"周期={self._period * 1000:.0f} ms 单帧限幅={self._max_step:.3f} rad"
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

    # ---- 回调 ---------------------------------------------------------

    def _on_joint_command(self, msg: Float64MultiArray) -> None:
        if len(msg.data) != DOF:
            self.get_logger().warn(
                f"关节目标维数不对：{len(msg.data)}，应为 {DOF}，丢弃"
            )
            return
        self._target = tuple(float(v) for v in msg.data)
        self._target_stamp = time.monotonic()

    def _on_gripper_command(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 2:
            self.get_logger().warn("夹爪指令需要 [宽度 mm, 力度 N]")
            return
        width, force = float(msg.data[0]), float(msg.data[1])
        with self._grip_lock:
            if self._gripping:
                return
            self._gripping = True
        try:
            self._backend.send_script(rg2_grip_script(width, force))
            self.get_logger().info(f"夹爪：宽度 {width:.1f} mm，力度 {force:.1f} N")
        except (UrError, ProtocolError) as exc:
            self.get_logger().error(f"夹爪指令失败：{exc}")
        finally:
            # RG2 脚本要跑完才释放；这段时间不发 servoj，避免打断
            threading.Timer(1.0, self._release_grip).start()

    def _release_grip(self) -> None:
        with self._grip_lock:
            self._gripping = False

    def _on_stop(self, request, response):  # noqa: ARG002 - 服务签名固定
        try:
            self._backend.send_script(stopj_script())
            self._target = None
            response.success = True
            response.message = "已发送 stopj"
        except UrError as exc:
            response.success = False
            response.message = f"stopj 失败：{exc}"
        return response

    # ---- 主循环 -------------------------------------------------------

    def _tick(self) -> None:
        try:
            state = self._backend.recv_state()
        except UrError as exc:
            self.get_logger().error(f"读取状态失败：{exc}")
            return
        if state is None:
            return
        self._last_q = state.q_actual
        self._publish_joint_state(state)

        if self._target is None or self._gripping:
            return
        if time.monotonic() - self._target_stamp > self._watchdog:
            # 任务层没在发新目标了：停发 servoj，让 UR watchdog 接管
            self._target = None
            self.get_logger().warn("目标超时，停止发送 servoj（由 UR watchdog 停机）")
            return
        try:
            check_joint_delta(state.q_actual, self._target, self._max_step)
            self._backend.send_script(servoj_script(self._target, self._period))
        except ProtocolError as exc:
            self.get_logger().error(f"目标被限幅拦截：{exc}")
            self._target = None
        except UrError as exc:
            self.get_logger().error(f"发送 servoj 失败：{exc}")

    def _publish_joint_state(self, state) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES)
        msg.position = list(state.q_actual)
        msg.velocity = list(state.qd_actual)
        self._joint_pub.publish(msg)

    # ---- 收尾 ---------------------------------------------------------

    def shutdown(self) -> None:
        """减速停机并关连接。重要性等级：A。"""
        try:
            self._backend.send_script(stopj_script())
        except UrError:
            pass
        self._backend.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node: ArmNode | None = None
    try:
        node = ArmNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
