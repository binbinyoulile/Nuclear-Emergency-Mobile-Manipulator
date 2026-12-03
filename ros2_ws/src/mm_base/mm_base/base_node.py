"""mm_base.base_node：真机底盘 ROS2 节点（rclpy）。

职责
----
1. 启动握手：清报警 → 使能 ×4 → 转速模式 ×4 → 零速；任一步应答超时就报错退出，
   绝不带着未知驱动器状态开始发速度；
2. 订阅 ``/{car}/wheel_command``（``mm_msgs/WheelCommand``，**左右轮角速度 rad/s**，
   与任务层 ``ChassisInterface.set_wheels()`` 同量纲）拆成四轮目标转速，限幅后按
   125 Hz 发 0x28 速度帧；
3. 收 0x601..0x604 反馈，按 1.35 m 里程计轮距积分位姿，发布 ``/{car}/odom`` 与
   ``/{car}/joint_states``；
4. 故障码非零、指令超时、CAN 发送失败、**反馈断流**时停止运动并报错。

话题
----
- 订阅：``/{car}/wheel_command``（``mm_msgs/WheelCommand``，rad/s）
- 订阅（可选）：``/cmd_vel``（``geometry_msgs/Twist``），遥控调试用，参数
  ``enable_twist`` 默认关——两个入口同时开会互相打架，默认只认任务层那条；
- 发布：``/{car}/odom``（``nav_msgs/Odometry``，frame ``map``）
- 发布：``/{car}/joint_states``（``sensor_msgs/JointState``，4 个轮关节）
- 广播：``map → {car}/base_link`` 的 TF（与 odom 同位姿；``SolveIK`` 与感知换算都查它）

**帧名必须是 ``map`` 而不是 ``odom``**：任务层把它当世界系用，仿真侧也是 ``map``。
发 ``odom`` 会让两轨的位姿语义不一致（首跑时车看起来"莫名其妙往一个方向偏"）。

``steer`` 字段的处理
--------------------
``WheelCommand`` 带一个前轮转角字段，那是仿真用转向节等效差速转弯的历史遗留。
真车是四轮差速、没有转向节，转角**进不来**。本节点不会静默丢：启动时打一条 INFO
说明，运行期每收到非零 ``steer`` 记一次 WARN（只记一次，不刷屏）。

参数
----
``car``（默认 ``car1``）、``can_interface``、``wheel_track``、``odom_wheel_track``、
``max_speed``、``max_yaw_rate``、``publish_rate``、``backend``、``invert_side``、
``cmd_timeout``、``feedback_timeout``、``startup_timeout``，含义见 docs/can_driver.md。

已知限制
--------
- 不做加减速规划：指令阶跃会直接变成轮速阶跃，真机首跑必须小步给；
- 只用驱动器内部速度环，没有厂家的转矩模式 + 125 Hz 上位 PI；
- 只有里程计位姿与 ``map→{car}/base_link`` 的 TF；不发布中间层 ``odom→base_link``
  （本工程只要世界系位姿，双臂座静态变换由 launch 补）。

重要性等级：A。
"""

from __future__ import annotations

import math
import sys
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

from mm_base.backend import CanBackend, CanError, LoopbackBackend, SocketCanBackend
from mm_base.kinematics import (
    DifferentialOdometry,
    WHEEL_SIDE_SIGN,
    distance_to_wheel_angle,
    rpm_to_wheel_radps,
    twist_to_wheel_speeds,
    wheel_radps_to_vendor,
    wheel_speeds_to_twist,
    yaw_to_quaternion,
)
from mm_base.protocol import (
    MODE_ACK_ID,
    ODOM_WHEEL_TRACK_M,
    WHEEL_TRACK_CMD_M,
    StartupError,
    disable_frame,
    driver_cmd_id,
    mps_to_rpm,
    parse_feedback,
    rpm_to_mps,
    run_startup_sequence,
    speed_value_frame,
)
from mm_msgs.msg import WheelCommand

#: 关节名，**顺序按仿真侧 ``WHEEL_JOINT_NAMES = [fl, fr, rl, rr]``**（``mobile_pick_place.py``）。
#: 驱动器编号仍是厂家顺序 1..4 = 左前/右前/右后/左后，发布时重排——两轨顺序必须一致，
#: 否则任何按 ``velocity[:4]`` 取值的下游都会把后轮接到对方身上，而且静默不报错。
JOINT_NAMES = {
    1: "wheel_fl_joint",
    2: "wheel_fr_joint",
    3: "wheel_rr_joint",
    4: "wheel_rl_joint",
}

#: 发布 ``/joint_states`` 时的驱动器顺序：左前、右前、**左后(4) → 右后(3)**，
#: 即与仿真侧 ``[fl, fr, rl, rr]`` 逐字一致。
JOINT_PUBLISH_ORDER = (1, 2, 4, 3)


def _qos_latest(depth: int = 1) -> QoSProfile:
    """控制/状态类话题的统一 QoS：只保留最新值。

    参数：
        depth: 队列深度。
    返回：
        RELIABLE / KEEP_LAST / VOLATILE 的 QoSProfile。
    重要性等级：B（控制话题丢旧值比排队安全）。
    """
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        durability=DurabilityPolicy.VOLATILE,
    )


class BaseCanNode(Node):
    """四轮底盘 CAN 节点。

    重要性等级：A（真机上直接驱动轮毂电机）。
    """

    def __init__(self) -> None:
        """建节点、校验参数、执行启动握手、创建话题与 125 Hz 定时器。

        异常：
            ValueError: 参数非法。
            CanError: CAN 打开/发送/接收失败。
            StartupError: 使能或模式应答超时。
        副作用：
            打开 CAN 后端；启动握手期间阻塞最长约 2×startup_timeout；
            失败时关闭后端并把异常抛给 main()。
        重要性等级：A。
        """
        super().__init__("mm_base_node")

        self.declare_parameter("car", "car1")
        self.declare_parameter("can_interface", "can0")
        self.declare_parameter("wheel_track", WHEEL_TRACK_CMD_M)
        self.declare_parameter("odom_wheel_track", ODOM_WHEEL_TRACK_M)
        self.declare_parameter("max_speed", 1.0)
        self.declare_parameter("max_yaw_rate", 1.0)
        self.declare_parameter("publish_rate", 125.0)
        self.declare_parameter("backend", "socketcan")
        self.declare_parameter("invert_side", False)
        self.declare_parameter("enable_twist", False)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("feedback_timeout", 0.25)
        self.declare_parameter("startup_timeout", 5.0)

        self._car = str(self.get_parameter("car").value).strip().strip("/") or "car1"
        self._can_interface = str(self.get_parameter("can_interface").value)
        self._wheel_track = self._float_param("wheel_track")
        self._odom_wheel_track = self._float_param("odom_wheel_track")
        self._max_speed = self._float_param("max_speed")
        self._max_yaw_rate = self._float_param("max_yaw_rate")
        self._publish_rate = self._float_param("publish_rate")
        self._backend_name = str(self.get_parameter("backend").value).strip().lower()
        self._invert_side = bool(self.get_parameter("invert_side").value)
        self._enable_twist = bool(self.get_parameter("enable_twist").value)
        self._cmd_timeout = self._float_param("cmd_timeout")
        self._feedback_timeout = self._float_param("feedback_timeout")
        self._startup_timeout = self._float_param("startup_timeout")
        self._validate_params()

        self.get_logger().info(
            f"底盘 CAN 节点 car={self._car}：backend={self._backend_name}, "
            f"interface={self._can_interface}, wheel_track={self._wheel_track:.3f} m, "
            f"odom_track={self._odom_wheel_track:.3f} m, "
            f"max_speed={self._max_speed:.2f} m/s, publish_rate={self._publish_rate:.0f} Hz"
        )

        self._backend: CanBackend | None = self._create_backend()
        try:
            self.get_logger().info("开始启动握手：清报警 → 使能 → 转速模式")
            run_startup_sequence(
                self._backend,
                timeout_s=self._startup_timeout,
                log=lambda message: self.get_logger().error(message),
            )
        except Exception:
            # 握手失败时主动关掉后端；异常继续向上抛，由 main() 打印并退出非零。
            self._backend.close()
            self._backend = None
            raise
        self.get_logger().info("启动握手完成，进入运行")

        # —— 最新反馈缓存（单线程执行器：订阅/定时器串行执行）——
        self._latest_speed_rpm = {n: 0 for n in range(1, 5)}
        self._odom = DifferentialOdometry(self._odom_wheel_track)
        self._odom_ready = False
        self._fault_latched = False
        #: 每个驱动器最后一次收到有效反馈的墙钟时间；超过 feedback_timeout 即锁存故障。
        self._last_feedback = {n: 0.0 for n in range(1, 5)}
        self._steer_warned = False

        # —— 指令缓存与看门狗 ——
        self._wheel_radps = (0.0, 0.0)
        self._twist = (0.0, 0.0)
        self._got_wheel = False
        self._got_twist = False
        self._last_cmd_time = time.monotonic()
        self._deadman_warned = False
        self._last_tick = time.monotonic()

        self._odom_pub = self.create_publisher(
            Odometry, f"/{self._car}/odom", _qos_latest(10)
        )
        #: map → {car}/base_link：任务层 SolveIK 与感知换算都要查这条链。只发里程计
        #: 不发 TF 时，solve_ik 会一直报“TF 查询失败”，而 /odom 看起来是正常的。
        self._tf_broadcaster = TransformBroadcaster(self)
        self._joint_pub = self.create_publisher(
            JointState, f"/{self._car}/joint_states", _qos_latest(10)
        )
        self.create_subscription(
            WheelCommand, f"/{self._car}/wheel_command", self._on_wheel_command, _qos_latest(10)
        )
        if self._enable_twist:
            self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, _qos_latest(10))
            self.get_logger().warn(
                "enable_twist=true：同时接受 /cmd_vel 遥控入口（调试用，任务运行时请关）"
            )
        self._timer = self.create_timer(1.0 / self._publish_rate, self._on_timer)

    # -- 参数与后端 --------------------------------------------------------

    def _float_param(self, name: str) -> float:
        """读取浮点参数并转成 float。

        参数：
            name: 参数名。
        返回：
            float 值。
        异常：
            ValueError: 参数不是数值。
        重要性等级：B（错误类型不能静默变 0）。
        """
        value = self.get_parameter(name).value
        try:
            return float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"参数 {name} 必须是数值，收到 {value!r}") from exc

    def _validate_params(self) -> None:
        """校验参数，避免除零、NaN 或无限速这类不可恢复的配置错误。

        异常：
            ValueError: 参数越界或非有限值。
        重要性等级：A（参数错误必须在启动时暴露，不能带病运行）。
        """
        for name in (
            "publish_rate",
            "wheel_track",
            "odom_wheel_track",
            "max_speed",
            "max_yaw_rate",
            "cmd_timeout",
            "startup_timeout",
        ):
            value = getattr(self, f"_{name}")
            if not math.isfinite(value):
                raise ValueError(f"{name} 必须是有限数值，收到 {value!r}")
        if self._publish_rate <= 0.0:
            raise ValueError("publish_rate 必须大于 0")
        if self._publish_rate > 1000.0:
            raise ValueError("publish_rate 不能超过 1000 Hz")
        if self._wheel_track <= 0.0:
            raise ValueError("wheel_track 必须大于 0")
        if self._odom_wheel_track <= 0.0:
            raise ValueError("odom_wheel_track 必须大于 0")
        if self._max_speed <= 0.0:
            raise ValueError("max_speed 必须大于 0")
        if self._max_yaw_rate < 0.0:
            raise ValueError("max_yaw_rate 不能为负")
        if self._cmd_timeout <= 0.0:
            raise ValueError("cmd_timeout 必须大于 0")
        if self._feedback_timeout <= 0.0:
            raise ValueError("feedback_timeout 必须大于 0")
        if self._startup_timeout <= 0.0:
            raise ValueError("startup_timeout 必须大于 0")
        if not self._car:
            raise ValueError("car 不能为空（话题前缀用，例如 car1）")
        if self._backend_name not in ("socketcan", "loopback"):
            raise ValueError("backend 只能是 'socketcan' 或 'loopback'")

    def _create_backend(self) -> CanBackend:
        """按参数创建传输后端。

        返回：
            SocketCanBackend 或 LoopbackBackend。
        异常：
            BackendUnavailable: SocketCAN 不可用（Windows/接口不存在）。
        重要性等级：A。
        """
        if self._backend_name == "loopback":
            self.get_logger().warn("backend=loopback：不接 CAN 硬件，仅用于台架/无硬件演练")
            return LoopbackBackend()
        return SocketCanBackend(self._can_interface)

    # -- 回调 --------------------------------------------------------------

    def _on_wheel_command(self, msg) -> None:
        """缓存任务层的轮指令（rad/s）；非法值丢弃且不改变缓存。

        参数：
            msg: ``mm_msgs/WheelCommand``，``left``/``right`` 是左右轮角速度 rad/s，
                ``steer`` 是前轮转角（真车没有转向节，见模块文档）。
        重要性等级：A（速度指令入口）。
        """
        left = float(msg.left)
        right = float(msg.right)
        steer = float(msg.steer)
        if not (math.isfinite(left) and math.isfinite(right) and math.isfinite(steer)):
            self.get_logger().warn(
                f"丢弃非法 wheel_command：left={left!r}, right={right!r}, steer={steer!r}"
            )
            return
        if abs(steer) > 1e-6 and not self._steer_warned:
            self._steer_warned = True
            self.get_logger().warn(
                f"收到非零前轮转角 {steer:.4f} rad，但真车是四轮差速、没有转向节，"
                "该字段不参与控制（左右轮速已包含差速效果）。只提示这一次"
            )
        self._wheel_radps = (left, right)
        self._got_wheel = True
        self._last_cmd_time = time.monotonic()
        self._deadman_warned = False

    def _on_cmd_vel(self, msg: Twist) -> None:
        """缓存 /cmd_vel（``enable_twist:=true`` 时的调试入口）。

        参数：
            msg: Twist 消息，只使用 linear.x 与 angular.z。
        副作用：
            更新目标缓存、看门狗时间戳；非法值不改变缓存。
        重要性等级：A（速度指令入口）。
        """
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)
        if not (math.isfinite(linear) and math.isfinite(angular)):
            self.get_logger().warn(
                f"丢弃非法 /cmd_vel：linear.x={linear!r}, angular.z={angular!r}"
            )
            return
        self._twist = (linear, angular)
        self._got_twist = True
        self._last_cmd_time = time.monotonic()
        self._deadman_warned = False

    def _on_timer(self) -> None:
        """125 Hz 主循环：推进回环时钟、收反馈、发四轮转速、发状态。

        异常：
            CanError: CAN 发送失败时不吞，向上抛给 main()。
        副作用：
            向四个驱动器写速度帧；更新里程计/关节状态并发布。
        重要性等级：A。
        """
        now = time.monotonic()
        dt = max(0.0, now - self._last_tick)
        self._last_tick = now
        # 回环后端用 dt 积分；真机后端 no-op。长时间卡顿后最多补 0.1 s，避免假车“瞬移”。
        if self._backend is not None:
            self._backend.advance(min(dt, 0.1))
        self._drain_feedback()
        self._check_feedback(now)
        targets = self._wheel_targets(now)
        if self._backend is not None:
            for driver in range(1, 5):
                rpm = mps_to_rpm(targets[driver])
                self._backend.send(driver_cmd_id(driver), speed_value_frame(rpm))
        self._publish_state()

    def _drain_feedback(self) -> None:
        """非阻塞收完当前所有反馈帧，更新缓存与里程计。

        副作用：
            更新转速缓存、里程计位姿与故障锁存；畸形帧记 warning 后丢弃。
        重要性等级：A。
        """
        if self._backend is None:
            return
        while True:
            frame = self._backend.recv(0.0)
            if frame is None:
                return
            can_id, data = frame
            if can_id == MODE_ACK_ID:
                continue  # 启动后的应答不再参与控制
            try:
                feedback = parse_feedback(can_id, data)
            except ValueError as exc:
                self.get_logger().warn(f"忽略畸形反馈帧 id=0x{can_id:X}: {exc}")
                continue
            if feedback is None:
                continue

            if feedback.encoder_counts is not None:
                self._odom.update_counts({feedback.driver: feedback.encoder_counts})
                self._last_feedback[feedback.driver] = time.monotonic()
                if not self._odom_ready and self._odom.integrated_sets > 0:
                    self._odom_ready = True
                    self.get_logger().info("里程计已对齐四轮编码器，开始发布 /odom")
            if feedback.speed_rpm is not None:
                self._latest_speed_rpm[feedback.driver] = feedback.speed_rpm
            if feedback.fault_code is not None and feedback.fault_code != 0:
                if not self._fault_latched:
                    self._fault_latched = True
                    self.get_logger().error(
                        f"驱动器 {feedback.driver} 故障码 0x{feedback.fault_code:04X}："
                        "目标速度已清零；请断电排查后重启节点（本节点不自动清故障）"
                    )

    def _check_feedback(self, now: float) -> None:
        """任何一路反馈断流超过 ``feedback_timeout`` 就锁存故障并停车。

        为什么必须查：四轮里程计要**四路齐**才积分，任一路断流时 ``/odom`` 会静默停在
        最后一帧位姿上，而 ``/joint_states`` 和速度帧照常工作——车继续跑，任务层却拿着
        一个冻住的位姿做路径跟随。这是"读不到状态就沿用旧值继续发指令"的完整形态。

        参数：
            now: ``time.monotonic()``。
        重要性等级：A（真车唯一的位置来源）。
        """
        for driver in range(1, 5):
            last = self._last_feedback[driver]
            if last <= 0.0:
                continue  # 从未收到过：交给 _odom_ready 判，不在这里误报
            if now - last <= self._feedback_timeout:
                continue
            if not self._fault_latched:
                self._fault_latched = True
                self.get_logger().error(
                    f"驱动器 {driver} 反馈中断 {now - last:.2f} s（> {self._feedback_timeout:.2f} s）："
                    "目标速度已清零，/odom 停止更新。请检查 CAN 线/驱动器供电后重启节点"
                )

    def _wheel_targets(self, now: float) -> dict[int, float]:
        """计算四个驱动器的目标线速度（厂家指令符号）。

        返回：
            ``{驱动器号: m/s}``；故障、未收到过指令、看门狗超时时全 0。
        """
        zero = {n: 0.0 for n in range(1, 5)}
        if self._fault_latched:
            return zero
        if not (self._got_wheel or self._got_twist):
            return zero
        if now - self._last_cmd_time > self._cmd_timeout:
            if not self._deadman_warned:
                self._deadman_warned = True
                self.get_logger().warn(
                    f"轮指令超过 {self._cmd_timeout:.2f} s 未更新，目标速度清零"
                )
            return zero

        if self._got_wheel:
            frame_left, frame_right = wheel_radps_to_vendor(
                self._wheel_radps[0],
                self._wheel_radps[1],
                max_speed=self._max_speed,
                invert_side=self._invert_side,
            )
        else:
            frame_left, frame_right = twist_to_wheel_speeds(
                self._twist[0],
                self._twist[1],
                wheel_track=self._wheel_track,
                max_speed=self._max_speed,
                max_yaw_rate=self._max_yaw_rate,
                invert_side=self._invert_side,
            )
        return {1: frame_left, 2: frame_right, 3: frame_right, 4: frame_left}

    def _publish_state(self) -> None:
        """发布 /odom 与 /joint_states。

        副作用：
            里程计首次对齐四轮后才发 /odom；/joint_states 每 tick 都发。
        重要性等级：A（导航与上层监视的输入）。
        """
        stamp = self.get_clock().now().to_msg()

        if self._odom_ready:
            x, y, yaw = self._odom.pose
            qz, qw = yaw_to_quaternion(yaw)
            odom = Odometry()
            odom.header.stamp = stamp
            # 帧名必须是 map：任务层把它当世界系用，仿真侧也是 map。
            odom.header.frame_id = "map"
            odom.child_frame_id = f"{self._car}/base_link"
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.position.z = 0.0
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw

            # 反馈转速已按厂家取负；右轮再取负还原成“前进为正”的物理量。
            left_mps = (
                rpm_to_mps(self._latest_speed_rpm[1])
                + rpm_to_mps(self._latest_speed_rpm[4])
            ) / 2.0
            right_mps = -(
                rpm_to_mps(self._latest_speed_rpm[2])
                + rpm_to_mps(self._latest_speed_rpm[3])
            ) / 2.0
            linear, angular = wheel_speeds_to_twist(
                left_mps, right_mps, self._odom_wheel_track
            )
            odom.twist.twist.linear.x = linear
            odom.twist.twist.angular.z = angular
            self._odom_pub.publish(odom)

            pose_tf = TransformStamped()
            pose_tf.header.stamp = stamp
            pose_tf.header.frame_id = "map"
            pose_tf.child_frame_id = f"{self._car}/base_link"
            pose_tf.transform.translation.x = x
            pose_tf.transform.translation.y = y
            pose_tf.transform.translation.z = 0.0
            pose_tf.transform.rotation.z = qz
            pose_tf.transform.rotation.w = qw
            self._tf_broadcaster.sendTransform(pose_tf)

        joints = JointState()
        joints.header.stamp = stamp
        joints.header.frame_id = "base_link"
        for driver in JOINT_PUBLISH_ORDER:
            joints.name.append(JOINT_NAMES[driver])
            # wheel_distance 是车轮前进距离（右轮已按符号还原）。
            joints.position.append(
                distance_to_wheel_angle(self._odom.wheel_distance(driver))
            )
            # 反馈转速是电机侧，已取负；右轮再按 WHEEL_SIDE_SIGN 还原成前进为正。
            joints.velocity.append(
                WHEEL_SIDE_SIGN[driver]
                * rpm_to_wheel_radps(self._latest_speed_rpm[driver])
            )
        self._joint_pub.publish(joints)

    # -- 关节点 ------------------------------------------------------------

    def shutdown_driver(self) -> None:
        """发失能帧并关闭后端；可重复调用。

        即使发送失败也要关闭后端；失败会写 ERROR 日志，不吞。
        """
        backend, self._backend = self._backend, None
        if backend is None:
            return
        try:
            for driver in range(1, 5):
                backend.send(driver_cmd_id(driver), disable_frame())
            self.get_logger().info("已发送四轮失能")
        except (CanError, ValueError) as exc:
            self.get_logger().error(f"关机失能失败：{exc}")
        finally:
            backend.close()

    def destroy_node(self) -> None:
        """节点销毁前确保失能并关闭 CAN。"""
        self.shutdown_driver()
        super().destroy_node()


def main(args=None) -> int:
    """节点入口；启动/运行失败返回非零，供 launch/systemd 发现。

    参数：
        args: rclpy 参数列表；None 时用 sys.argv。
    返回：
        0 正常退出；1 启动或运行失败。
    重要性等级：A（失败必须让上层看见）。
    """
    rclpy.init(args=args)
    node: BaseCanNode | None = None
    try:
        node = BaseCanNode()
        rclpy.spin(node)
        return 0
    except KeyboardInterrupt:
        return 0
    except (StartupError, CanError, ValueError) as exc:
        if node is not None:
            node.get_logger().error(f"底盘节点退出：{exc}")
        else:
            print(f"[mm_base] 启动失败：{exc}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.shutdown_driver()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
