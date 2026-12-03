"""mm_arm.kinematics：UR10 + RG2 的正解与逆解（纯 numpy，不 import mujoco / mink）。

为什么真机驱动自己算逆解
------------------------
任务层只发**世界坐标**目标，逆解在驱动侧做（``mm_msgs/SolveIK`` 契约）。仿真侧由
``mm_sim_bridge`` 用 mink + MuJoCo 求解；真机控制柜上没有 MuJoCo，也不该为一个逆解
往工控机上装整套物理引擎。所以这里用**与仿真模型逐位相同的连杆链**写一份纯 numpy
实现，并用 ``scripts/check_arm_kinematics.py`` 与 MuJoCo 的正解逐点对拍。

连杆链的出处
------------
全部取自 ``models/universal_robots_ur10e/ur10_rg2.xml``（MuJoCo 定义）：

- ``base`` 自身 ``quat="0 0 0 -1"``（绕 z 转 180°）；
- ``shoulder_link`` pos=(0,0,0.181)，``shoulder_pan_joint`` 轴 +z；
- ``upper_arm_link`` pos=(0,0.176,0)、quat=(1,0,1,0)（绕 y 180°），``shoulder_lift_joint`` 轴 +y；
- ``forearm_link`` pos=(0,-0.137,0.613)，``elbow_joint`` 轴 +y；
- ``wrist_1_link`` pos=(0,0,0.571)、quat=(1,0,1,0)，``wrist_1_joint`` 轴 +y；
- ``wrist_2_link`` pos=(0,0.135,0)，``wrist_2_joint`` 轴 +z；
- ``wrist_3_link`` pos=(0,0,0.12)，``wrist_3_joint`` 轴 +y；
- ``pinch`` 相对 ``wrist_3_link``：经 ``onrobot_rg2_mount``(pos 0,0.1,0 / quat Rx(-90°))
  → ``rg2_face``(quat Rz(+90°)) → 本体 50 mm → 抓取点 140 mm，合起来
  ``T(0,0.1,0) · Rx(-90°) · Rz(+90°) · T(0,0,0.19)``。

**这些常量不许手改**：改模型必须跑 ``check_arm_kinematics.py``，它会把本模块的正解与
MuJoCo 的 ``site_xpos`` / ``site_xmat`` 逐点对比，不一致直接 FAIL。

约定
----
- 关节角 6 维，rad，顺序 ``shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3``；
- 末端位姿指 **pinch 站点**（两指之间的抓取点），不是法兰；
- 坐标系是 **臂座系**（MuJoCo 里 ``base`` 体那一级，含它自己的 180° 旋转）。

重要性等级：A（真机运动学，错了会撞）。
"""

from __future__ import annotations

import math

import numpy as np

#: 关节数。
DOF = 6

#: 各关节的名字，顺序与关节角一致。
JOINT_NAMES = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

#: 关节限位 rad，出处 ``ur10_rg2.xml`` 的 joint ``range``：
#: 默认类 ``range="-6.28319 6.28319"``，``size3_limited``（肘）改成 ``±3.1415``。
JOINT_LIMITS: tuple[tuple[float, float], ...] = (
    (-6.28319, 6.28319),
    (-6.28319, 6.28319),
    (-3.1415, 3.1415),
    (-6.28319, 6.28319),
    (-6.28319, 6.28319),
    (-6.28319, 6.28319),
)

#: 连杆链：每节 = (父坐标系下的平移, 父坐标系下的四元数 wxyz, 关节轴)。
#: 换算顺序与 MuJoCo 一致：``parent · T(pos) · R(quat) · R(axis, q)``。
#:
#: 起点是**臂座系本身**（``base`` 体），它自己那个 ``quat="0 0 0 -1"`` 在换算界面上
#: 已经抵消掉，**不要**再写进来——写了就等于转两次（实测位置差 2.9 m、姿态差 180°）。
_LINKS: tuple[
    tuple[tuple[float, float, float], tuple[float, float, float, float],
          tuple[float, float, float]],
    ...,
] = (
    ((0.0, 0.0, 0.181), (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),      # shoulder_link：pan 绕 z
    ((0.0, 0.176, 0.0), (1.0, 0.0, 1.0, 0.0), (0.0, 1.0, 0.0)),      # upper_arm_link：lift 绕 y
    ((0.0, -0.137, 0.613), (1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),   # forearm_link：elbow 绕 y
    ((0.0, 0.0, 0.571), (1.0, 0.0, 1.0, 0.0), (0.0, 1.0, 0.0)),      # wrist_1_link：绕 y
    ((0.0, 0.135, 0.0), (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),      # wrist_2_link：绕 z
    ((0.0, 0.0, 0.12), (1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),       # wrist_3_link：绕 y
)

#: 逆解用的臂座系相对固定基座模型的镜像：**必须与 ``mission_core.FIXED_BASE_ROT``
#: 逐位一致**（``scripts/check_ports.py`` 会断言）。放在这里而不是 ``base_node``，
#: 是因为 ``base_node`` 要 import rclpy，Windows 上导入不了、断言也就跑不起来。
FIXED_BASE_ROT = np.diag([-1.0, -1.0, 1.0])

#: wrist_3 → pinch 的固定变换：mount(pos 0,0.1,0, Rx(-90°)) · rg2_face(Rz(+90°)) · 0.19 m。
_TOOL_OFFSET_M = 0.19


def _quat_to_matrix(quat: tuple[float, float, float, float]) -> np.ndarray:
    """四元数 wxyz → 3×3 旋转矩阵。

    参数：
        quat: (w, x, y, z)。
    返回：
        3×3 正交矩阵。
    重要性等级：B。
    """
    w, x, y, z = quat
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < 1e-12:
        return np.eye(3)
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def _axis_rotation(axis: tuple[float, float, float], angle: float) -> np.ndarray:
    """罗德里格斯公式：绕单位轴转 angle 的 3×3 矩阵。

    参数：
        axis: 旋转轴（会被归一化）。
        angle: 转角，rad。
    返回：
        3×3 旋转矩阵。
    重要性等级：B。
    """
    vector = np.asarray(axis, dtype=float)
    norm = float(np.linalg.norm(vector))
    if norm < 1e-12:
        return np.eye(3)
    x, y, z = vector / norm
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return np.array(
        [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ],
        dtype=float,
    )


def _tool_transform() -> np.ndarray:
    """wrist_3 → pinch 的 4×4 齐次变换。

    三段的出处（``ur10_rg2.xml`` 190/194/215 行）：

    - ``onrobot_rg2_mount``：pos (0,0.1,0)、quat ``0.707107 -0.707107 0 0`` → ``Rx(-90°)``；
    - ``rg2_face``：quat ``0.707107 0 0 0.707107`` → ``Rz(+90°)``；
    - ``pinch`` 站点自身：quat ``0 0 0 1``，MuJoCo 的四元数是 **(w,x,y,z)**，
      所以这是 **Rz(180°)** 而不是单位阵。漏掉它，位置对得上、姿态整整差 180°
      （2026-12-03 第一次对拍就是这么挂的：位置 0.0000 mm，姿态 180.0000°）。

    返回：
        4×4 矩阵；位置 (0, 0.29, 0)，姿态 ``Rx(-90°)·Rz(+90°)·Rz(180°)``。
    重要性等级：B。
    """
    rx = _quat_to_matrix((math.sqrt(0.5), -math.sqrt(0.5), 0.0, 0.0))
    rz = _quat_to_matrix((math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)))
    site = _quat_to_matrix((0.0, 0.0, 0.0, 1.0))
    out = np.eye(4)
    out[:3, :3] = rx @ rz @ site
    # 平移在 wrist_3 系：先 (0,0.1,0) 到 mount，再沿其旋转后的 z 走 0.19 m。
    out[:3, 3] = np.array([0.0, 0.1, 0.0]) + (rx @ rz) @ np.array([0.0, 0.0, _TOOL_OFFSET_M])
    return out


def forward(q) -> np.ndarray:
    """正解：关节角 → pinch 位姿（臂座系）。

    参数：
        q: 6 维关节角，rad。
    返回：
        4×4 齐次变换。
    异常：
        ValueError: 维数不对。
    重要性等级：A（与 MuJoCo 逐点对拍的对象）。
    """
    angles = np.asarray(q, dtype=float).reshape(-1)
    if angles.size != DOF:
        raise ValueError(f"关节角必须是 {DOF} 维，收到 {angles.size}")
    transform = np.eye(4)
    for index, (translation, quat, axis) in enumerate(_LINKS):
        step = np.eye(4)
        step[:3, :3] = _quat_to_matrix(quat)
        step[:3, 3] = np.asarray(translation, dtype=float)
        transform = transform @ step
        rotate = np.eye(4)
        rotate[:3, :3] = _axis_rotation(axis, float(angles[index]))
        transform = transform @ rotate
    return transform @ _tool_transform()


def clip_to_limits(q) -> np.ndarray:
    """把关节角夹到 :data:`JOINT_LIMITS` 内。

    只用于**求解器内部**迭代；对外校验请用 ``within_limits``，越界要报错而不是悄悄夹。

    参数：
        q: 6 维关节角。
    返回：
        夹紧后的数组。
    重要性等级：B。
    """
    angles = np.asarray(q, dtype=float).reshape(-1).copy()
    for index, (low, high) in enumerate(JOINT_LIMITS):
        angles[index] = min(max(angles[index], low), high)
    return angles


def within_limits(q) -> tuple[bool, str]:
    """检查关节角是否在限位内。

    参数：
        q: 6 维关节角。
    返回：
        (是否合法, 说明)。不合法时说明里带具体关节名与数值。
    重要性等级：A（真机发运动指令前的最后一道闸）。
    """
    angles = np.asarray(q, dtype=float).reshape(-1)
    if angles.size != DOF:
        return False, f"关节角必须是 {DOF} 维，收到 {angles.size}"
    if not np.all(np.isfinite(angles)):
        return False, f"关节角含非有限值：{angles.tolist()}"
    for index, (low, high) in enumerate(JOINT_LIMITS):
        if angles[index] < low or angles[index] > high:
            return False, (
                f"{JOINT_NAMES[index]} = {angles[index]:.4f} rad 超出 "
                f"[{low:.4f}, {high:.4f}]"
            )
    return True, ""


def pose_error(current: np.ndarray, target_pos: np.ndarray, target_rot: np.ndarray) -> np.ndarray:
    """计算 6 维位姿误差（位置 m + 姿态用轴角向量 rad）。

    参数：
        current: 当前 4×4 位姿。
        target_pos: 目标位置 (3,)。
        target_rot: 目标 3×3 旋转。
    返回：
        6 维误差 [位置误差, 姿态误差]。
    重要性等级：B。
    """
    position = np.asarray(target_pos, dtype=float) - current[:3, 3]
    rot = np.asarray(target_rot, dtype=float) @ current[:3, :3].T
    # 旋转矩阵 → 轴角：用四元数最稳（trace 公式在 ±180° 附近会退化）
    trace = float(np.trace(rot))
    angle = math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0)))
    if angle < 1e-9:
        orientation = np.zeros(3)
    elif angle > math.pi - 1e-6:
        # 接近 ±180°：取对角线最大的一列，避免除零
        axis = np.sqrt(np.maximum((np.diag(rot) + 1.0) / 2.0, 0.0))
        index = int(np.argmax(axis))
        axis[index] = max(axis[index], 1e-9)
        sign = 1.0 if rot[(index + 1) % 3, (index + 2) % 3] >= 0 else -1.0
        orientation = axis * angle * sign
    else:
        skew = (rot - rot.T) / (2.0 * math.sin(angle))
        orientation = angle * np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
    return np.concatenate([position, orientation])


def _jacobian(q: np.ndarray) -> np.ndarray:
    """数值雅可比 6×6（位置 3 行 + 姿态 3 行）。

    用中心差分而不是解析式：解析雅可比每换一次模型就要跟着推导一遍，数值法改模型
    只改 :data:`_LINKS`，这里不动。

    参数：
        q: 6 维关节角。
    返回：
        6×6 雅可比（行 = 误差分量，列 = 关节）。
    """
    step = 1e-6
    base = forward(q)
    jac = np.zeros((6, DOF))
    for index in range(DOF):
        probe = q.copy()
        probe[index] += step
        moved = forward(probe)
        jac[:3, index] = (moved[:3, 3] - base[:3, 3]) / step
        jac[3:, index] = pose_error(base, base[:3, 3], moved[:3, :3])[3:] / step
    return jac


def inverse(
    target_pos,
    target_rot,
    seed=None,
    tolerance: float = 1e-4,
    max_iterations: int = 200,
    damping: float = 1e-3,
) -> tuple[np.ndarray, float]:
    """逆解：目标位姿 → 关节角（阻尼最小二乘）。

    参数：
        target_pos: 目标位置 (3,)，臂座系，m。
        target_rot: 目标姿态 3×3。
        seed: 初始关节角；None 用全零（与 ``HOME_QPOS`` 同源时收敛最好）。
        tolerance: 位置残差停止阈值，m。
        max_iterations: 迭代上限。
        damping: 阻尼系数 λ；太小会在奇异位形附近发散。
    返回：
        (关节角, 位置残差 m)。残差超限时由调用方决定丢弃还是重试。
    重要性等级：A（真机每一个运动目标都经这里）。
    """
    start = np.zeros(DOF) if seed is None else np.asarray(seed, dtype=float).reshape(-1)
    if start.size != DOF:
        raise ValueError(f"种子必须是 {DOF} 维，收到 {start.size}")
    q = clip_to_limits(start)
    position = np.asarray(target_pos, dtype=float).reshape(3)
    rotation = np.asarray(target_rot, dtype=float).reshape(3, 3)
    for _ in range(int(max_iterations)):
        current = forward(q)
        error = pose_error(current, position, rotation)
        if float(np.linalg.norm(error[:3])) < tolerance:
            break
        jac = _jacobian(q)
        # dq = Jᵀ (J Jᵀ + λ²I)⁻¹ e —— 冗余维度上更稳，也天然抑制大跳变
        matrix = jac @ jac.T + (damping ** 2) * np.eye(6)
        try:
            step = jac.T @ np.linalg.solve(matrix, error)
        except np.linalg.LinAlgError:
            break
        q = clip_to_limits(q + 0.5 * step)
    return q, float(np.linalg.norm(forward(q)[:3, 3] - position))
