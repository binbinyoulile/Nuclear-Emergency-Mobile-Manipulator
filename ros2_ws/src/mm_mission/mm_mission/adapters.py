"""把 ROS 话题封装成任务层的硬件端口。

直接实现仓库根 ``robot_interface.py`` 的抽象基类（Clock / Lidar / Chassis / Arm /
Gripper / Perception）：方法签名由 ABC 强制检查，少实现一个方法在构造对象时就会
报 TypeError，而不是跑到任务中途才 AttributeError。

感知接口已经按设计草案收敛为 ``estimate_target()`` 与 ``object_pose()``：
任务层不该关心像素，取图与检测都在 ``mm_target_localizer`` 里完成。
"""

from __future__ import annotations

import numpy as np

import mission_core
from robot_interface import (
    ArmInterface,
    ChassisInterface,
    Clock,
    GripperInterface,
    LidarInterface,
    PerceptionInterface,
    RobotIO,
)

from .trajectory import JointTrajectory, ScalarTrajectory

__all__ = [
    "RobotIO",
    "RosArm",
    "RosChassis",
    "RosClock",
    "RosGripper",
    "RosPerception",
]

#: 仿真侧 ``/joint_states`` 的轮关节顺序（``mobile_pick_place.WHEEL_JOINT_NAMES``）。
#: 真机驱动必须发布同样的顺序；这里按名字查表，顺序写错也不会静默接反。
SIM_WHEEL_ORDER = (
    "wheel_fl_joint",
    "wheel_fr_joint",
    "wheel_rl_joint",
    "wheel_rr_joint",
)


class RosClock(Clock):
    """任务时钟：``step()`` 停到下一帧。

    ``clock_source:=sim``（默认）——仿真时间由 ``mm_sim_bridge`` 发布，``step()`` 等到
    ``/clock`` 递增即返回，所以每一轮"读状态 → 算指令 → 写指令"恰好对应一个 20 ms 控制帧。

    ``clock_source:=wall``——真机没有仿真桥，也就没有 ``/clock``。这时 ``step()`` 按墙钟
    定时：睡到 ``上一帧 + frame_dt`` 再返回。**这不是"把仿真时间换成墙钟时间"的偷懒**：
    任务层的所有 wait/插值都以 ``clock.dt`` 为步长，真机上必须有东西推进它，否则
    ``wait_next_frame()`` 会一直等一个永远不会来的 ``/clock``，60 s 后 ``wait_ready``
    超时、节点退出——那天实测就是这么挂的。

    每帧把两车最近一次轮速指令重发一遍：桥的帧同步要求每帧各收到一条
    ``wheel_command``，而任务层在机械臂动作、视觉等待等阶段不会重新下发底盘指令
    （仿真里 ctrl 会一直保持，话题里不会）。重发等于把"指令保持"这个语义补齐。
    """

    def __init__(self, node, source: str = "sim") -> None:
        self._node = node
        self._source = str(source).strip().lower() or "sim"
        if self._source not in ("sim", "wall"):
            raise ValueError(f"clock_source 只能是 sim / wall，收到 {source!r}")
        self._deadline = 0.0

    @property
    def source(self) -> str:
        return self._source

    @property
    def now(self) -> float:
        return float(self._node.sim_time)

    @property
    def dt(self) -> float:
        return float(self._node.frame_dt)

    def step(self) -> None:
        self._node.wait_next_frame()
        self._node.flush_wheel_commands()


class LidarView(LidarInterface):
    """雷达派生量的只读视图，字段名与仿真侧 ``LidarScanner`` 保持一致。

    扫描本身在桥的帧循环里按 10 Hz 做（仿真物理的一部分），任务侧只读结果，
    所以 ``scan()``/``scan_if_due()`` 是空操作。
    """

    __slots__ = (
        "front_blocked",
        "front_min",
        "front_lateral",
        "front_lateral_signed",
        "left_min",
        "right_min",
        "rear_min",
        "rear_clear",
        "last_scan_time",
        "_node",
        "_peer_avoidance",
    )

    def __init__(self, node) -> None:
        self._node = node
        self.front_blocked = False
        self.front_min = float("inf")
        self.front_lateral = float("inf")
        self.front_lateral_signed = 0.0
        self.left_min = float("inf")
        self.right_min = float("inf")
        self.rear_min = float("inf")
        self.rear_clear = float("inf")
        self.last_scan_time = -1e9
        self._peer_avoidance = True

    def update(self, msg) -> None:
        self.front_blocked = bool(msg.front_blocked)
        self.front_min = float(msg.front_min)
        self.front_lateral = float(msg.front_lateral)
        self.front_lateral_signed = float(msg.front_lateral_signed)
        self.left_min = float(msg.left_min)
        self.right_min = float(msg.right_min)
        self.rear_min = float(msg.rear_min)
        self.rear_clear = float(msg.rear_clear)
        self.last_scan_time = (
            msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        )

    @property
    def peer_avoidance(self) -> bool:
        return self._peer_avoidance

    @peer_avoidance.setter
    def peer_avoidance(self, value: bool) -> None:
        # 桥在帧边界读这个话题决定要不要把同伴车算进动态障碍
        self._peer_avoidance = bool(value)
        self._node.publish_peer_avoidance(self._peer_avoidance)

    def scan(self) -> None:
        """空操作：扫描由仿真桥按 10 Hz 完成。"""

    def scan_if_due(self) -> None:
        """空操作：扫描由仿真桥按 10 Hz 完成。"""


class RosChassis(ChassisInterface):
    """单台底盘的读写端口。

    ``left_cmd/right_cmd/steer_cmd`` 是控制器自己的输出缓存（与单进程实现一致），
    ``min_other_separation`` 由路径控制器逐帧刷新。
    """

    def __init__(self, node, index: int) -> None:
        self.name = f"CAR{index + 1}"
        self._node = node
        self._index = index
        self.lidar = LidarView(node)
        self.left_cmd = 0.0
        self.right_cmd = 0.0
        self.steer_cmd = 0.0
        self.min_other_separation = float("inf")

    def pose(self) -> tuple[np.ndarray, float]:
        pos, yaw, _, _ = self._node.odom(self._index)
        return pos.copy(), float(yaw)

    def speed(self) -> float:
        return float(self._node.odom(self._index)[2])

    def set_wheels(self, left: float, right: float, steer: float) -> None:
        self.left_cmd = float(left)
        self.right_cmd = float(right)
        self.steer_cmd = float(steer)
        self._node.publish_wheel(self._index, left, right, steer)

    def wheel_speeds(self) -> np.ndarray:
        """实测四轮角速度，**按关节名查表**而不是按位置切片。

        两轨的 ``/joint_states`` 顺序必须一致（``mm_base`` 已按仿真侧
        ``WHEEL_JOINT_NAMES = [fl, fr, rl, rr]`` 重排），但按名字取是唯一能真正防住
        "后轮接反"的写法——按下标取时，顺序一错只会静默给出对方的值。

        返回：
            4 维数组，顺序固定为 ``[左前, 右前, 左后, 右后]``（与仿真侧一致）；
            缺状态时返回全零（速度只用于展示与告警，不参与控制律）。
        """
        state = self._node.chassis_joint(self._index)
        if state is None:
            return np.zeros(4, dtype=float)
        by_name = dict(zip(state.name, state.velocity))
        out = np.zeros(4, dtype=float)
        for index, joint in enumerate(SIM_WHEEL_ORDER):
            out[index] = float(by_name.get(joint, 0.0))
        return out

    def contacts_with(self, other) -> int:
        return int(self._node.contacts)


class RosArm(ArmInterface):
    """六轴机械臂端口：插值在任务侧完成，逆解走驱动侧服务。

    ``start_world`` 直接吃世界坐标；``start_fixed`` 的入参是**固定基座坐标系**
    （与单进程的 ``solve_ik_fixed`` 同一个系，即 ``arm_ik_scene.xml`` 的 base 体），
    它和 TF 的 ``car1/arm_base_link`` 差一个 ``mission_core.FIXED_BASE_ROT``，
    换算顺序见 ``start_fixed``。工具姿态一律随请求下发（见 ``start_world``）。
    """

    def __init__(self, node, clock: RosClock) -> None:
        self._node = node
        self._clock = clock
        self._traj: JointTrajectory | None = None
        self._hold_q: np.ndarray | None = None

    def joint_positions(self) -> np.ndarray:
        """实测关节角。

        异常：
            RuntimeError: 还没收到 ``/car1/arm/joint_states``。

        **不能返回全零**：这个值同时是 ``JointTrajectory`` 的起点和
        ``choose_grasp_spin`` 的 travel 惩罚项，凭空给一组 0 会让任务层在捏造的姿态上
        做"选最优抓取自旋角"的决策——而且看起来一切正常。
        """
        q = self._node.arm_joint_positions()
        if q is None:
            raise RuntimeError("尚未收到 /car1/arm/joint_states，无法确定当前关节角")
        return q.copy()

    def set_joint_targets(self, q: np.ndarray) -> None:
        self._traj = None
        self._hold_q = np.asarray(q, dtype=float).copy()
        self._node.publish_arm(self._hold_q)

    def start_fixed(self, target_pos_fixed, duration, target_quat=None) -> None:
        """固定基座系目标 → 臂座系 → 世界系 → 逆解服务。

        漏掉 ``FIXED_BASE_ROT`` 不会报错：机械臂会安静地走到关于臂座镜像的位置
        （残差只有几毫米，看不出来），整段投放姿态就全错了。
        """
        local = mission_core.FIXED_BASE_ROT.T @ np.asarray(
            target_pos_fixed, dtype=float
        )
        target_world = self._node.arm_base_to_world(local)
        self.start_world(target_world, duration, target_quat)

    def start_world(self, target_pos_world, duration, target_quat=None) -> None:
        """世界坐标目标位置 → 逆解服务；工具姿态原样随请求下发。

        ``target_quat`` 是固定基座坐标系（wxyz）。**不能丢**：抓取要求工具绕自身 Z 轴转到
        两指横跨杆身（RG2 的开合轴在站点 +x 上，用 0°/180°；2F-85 在 +y 上，用 ±90°，
        见 mission_core.GRASP_SPIN_CANDIDATES_DEG）。退回 0° 会让两指沿杆长方向闭合，
        夹爪照常闭合、力也有读数，但杆一根都不会被拿起来（实测单进程强制 0° 复现：
        力 12 N、杆原地不动）。
        """
        quat = (
            mission_core.TARGET_QUAT
            if target_quat is None
            else np.asarray(target_quat, dtype=float)
        )
        q_ik, error = self._node.solve_ik_world(
            np.asarray(target_pos_world, dtype=float), quat
        )
        if error > 0.02:
            raise RuntimeError(f"IK 残差过大：{error * 1000:.1f} mm，目标不可达")
        self._traj = JointTrajectory(self.joint_positions(), q_ik, duration)
        self._hold_q = self._traj.q.copy()
        self._node.publish_arm(self._traj.q)

    def tick(self) -> None:
        if self._traj is None:
            return
        q = self._traj.update(self._clock.dt)
        self._hold_q = q.copy()
        self._node.publish_arm(q)
        if self._traj.done:
            self._traj = None

    def hold(self) -> None:
        if self._hold_q is None:
            self._hold_q = self.joint_positions()
        self._node.publish_arm(self._hold_q)

    @property
    def active(self) -> bool:
        return self._traj is not None

    def tool_position(self) -> np.ndarray:
        """夹持点（pinch 站点）的世界坐标，来自 ``car1/pinch`` TF。"""
        return self._node.tf_position("car1/pinch")

    def solve_ik(self, pos_world, target_quat=None) -> tuple[np.ndarray, float]:
        """世界坐标 + 工具姿态 → (关节角, 残差)。

        姿态要真的用上：`choose_grasp_spin` 就是靠比较不同自旋角的残差与舒适度来选抓取
        姿态的，姿态一被忽略，所有候选的分数都一样，选择就退化成"永远取第一个"。
        """
        quat = (
            mission_core.TARGET_QUAT
            if target_quat is None
            else np.asarray(target_quat, dtype=float)
        )
        return self._node.solve_ik_world(np.asarray(pos_world, dtype=float), quat)


class RosGripper(GripperInterface):
    """二指夹爪端口：开合插值在任务侧完成，指令流式下发。"""

    def __init__(self, node, clock: RosClock) -> None:
        self._node = node
        self._clock = clock
        self._traj: ScalarTrajectory | None = None
        self._value = 0.0

    def start(self, value: float, duration: float) -> None:
        # 只登记轨迹，不立刻下发目标值：否则第一帧就会从当前值跳到目标值
        self._traj = ScalarTrajectory(self._value, float(value), duration)

    def tick(self) -> None:
        if self._traj is None:
            return
        self._value = self._traj.update(self._clock.dt)
        self._node.publish_gripper(self._value)
        if self._traj.done:
            self._traj = None

    def hold(self) -> None:
        self._node.publish_gripper(self._value)

    @property
    def active(self) -> bool:
        return self._traj is not None

    def force(self) -> float:
        state = self._node.gripper_state()
        return 0.0 if state is None else float(state.effort)


class RosPerception(PerceptionInterface):
    """目标感知端口：触发一帧采集，等待感知节点给出新的估计。"""

    def __init__(self, node) -> None:
        self._node = node

    def estimate_target(self) -> np.ndarray:
        return self._node.request_estimate()

    def object_pose(self) -> tuple[np.ndarray, np.ndarray]:
        return self._node.object_pose()
