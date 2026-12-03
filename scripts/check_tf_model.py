"""TF 用的 URDF 与 mm_arm.kinematics 是否同源。

为什么需要这个脚本
------------------
真机上 ``robot_state_publisher`` 发布的 ``car1/pinch`` 位姿来自
``mm_bringup/urdf/ur10_rg2_tf.urdf``，而 ``SolveIK`` 服务算关节角用的是
``mm_arm/kinematics.py`` 的连杆链。两份数据一旦分叉，症状是"TF 看着在动、逆解也
不报错，但机械臂安静地走到偏了 18 cm 的地方"——这类错误在仿真里永远看不出来。

判据：把 URDF 的正解与 ``FIXED_BASE_ROT @ kinematics.forward(q)`` 逐点对比
（``FIXED_BASE_ROT`` 是底盘臂座系与 IK 固定基座系之间的 180° 旋转，见
``mission_core.py`` 的注释）。位置容差 0.1 mm、姿态容差 0.01°，与
``check_arm_kinematics.py`` 对 MuJoCo 的容差一致。

用法::

    python scripts/check_tf_model.py

重要性等级：A（真机 TF 与逆解的唯一来源校验）。
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
URDF_PATH = REPO_ROOT / "ros2_ws" / "src" / "mm_bringup" / "urdf" / "ur10_rg2_tf.urdf"
ARM_SRC = REPO_ROOT / "ros2_ws" / "src" / "mm_arm"

#: 正解对拍的随机组数。
SAMPLES = 200


def _rpy_matrix(rpy: tuple[float, float, float]) -> np.ndarray:
    """URDF 的固定轴 rpy（R = Rz·Ry·Rx）→ 3×3。"""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _axis_rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    """罗德里格斯公式。"""
    norm = float(np.linalg.norm(axis))
    if norm < 1e-12:
        return np.eye(3)
    x, y, z = axis / norm
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return np.array(
        [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ]
    )


def _parse_urdf(path: Path):
    """返回 (根 link 名, {child: 关节信息})。"""
    root = ET.parse(path).getroot()
    joint_of: dict[str, dict] = {}
    for joint in root.findall("joint"):
        name = joint.get("name")
        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")
        origin = joint.find("origin")
        xyz = (0.0, 0.0, 0.0)
        rpy = (0.0, 0.0, 0.0)
        if origin is not None:
            if origin.get("xyz"):
                xyz = tuple(float(v) for v in origin.get("xyz").split())
            if origin.get("rpy"):
                rpy = tuple(float(v) for v in origin.get("rpy").split())
        axis = (1.0, 0.0, 0.0)
        axis_node = joint.find("axis")
        if axis_node is not None and axis_node.get("xyz"):
            axis = tuple(float(v) for v in axis_node.get("xyz").split())
        joint_of[child] = {
            "name": name,
            "parent": parent,
            "type": joint.get("type"),
            "xyz": xyz,
            "rpy": rpy,
            "axis": axis,
        }
    all_children = set(joint_of)
    all_parents = {info["parent"] for info in joint_of.values()}
    roots = sorted(all_parents - all_children)
    if len(roots) != 1:
        raise SystemExit(f"URDF 根 link 不唯一：{roots}")
    return roots[0], joint_of


def _chain_to(joint_of: dict[str, dict], target: str) -> list[dict]:
    """从根到 target 的关节列表（正序）。"""
    chain: list[dict] = []
    node = target
    while node in joint_of:
        info = joint_of[node]
        chain.append(info)
        node = info["parent"]
    chain.reverse()
    return chain


def _fk(chain: list[dict], q_by_joint: dict[str, float]) -> np.ndarray:
    """沿链做正解，返回 4×4。"""
    transform = np.eye(4)
    for info in chain:
        step = np.eye(4)
        step[:3, :3] = _rpy_matrix(info["rpy"])
        step[:3, 3] = np.asarray(info["xyz"], dtype=float)
        transform = transform @ step
        if info["type"] in ("revolute", "continuous"):
            angle = float(q_by_joint.get(info["name"], 0.0))
            rotate = np.eye(4)
            rotate[:3, :3] = _axis_rotation(np.asarray(info["axis"], dtype=float), angle)
            transform = transform @ rotate
    return transform


def main() -> int:
    """跑三组断言；全部通过返回 0。"""
    sys.path.insert(0, str(ARM_SRC))
    from mm_arm import kinematics  # noqa: E402 - 路径要先插入

    if not URDF_PATH.exists():
        print(f"[FAIL] 找不到 URDF：{URDF_PATH}")
        return 1
    root_link, joint_of = _parse_urdf(URDF_PATH)
    print(f"URDF 根 link：{root_link}；关节 {len(joint_of)} 个")

    failures: list[str] = []

    # ---- 1. 结构检查 ----
    expected_labels = set(kinematics.JOINT_NAMES)
    actual_labels = {info["name"] for info in joint_of.values()}
    missing = expected_labels - actual_labels
    if missing:
        failures.append(f"URDF 缺关节：{sorted(missing)}")
    if "pinch" not in joint_of:
        failures.append("URDF 里没有 pinch")
    if root_link != "arm_base_link":
        failures.append(f"URDF 根 link 应为 arm_base_link，实际 {root_link}")
    print(f"[1] 结构：{'PASS' if not failures else 'FAIL'}")

    chain = _chain_to(joint_of, "pinch")

    # ---- 2. 正解对拍 ----
    rng = np.random.default_rng(20261203)
    worst_pos = 0.0
    worst_rot = 0.0
    for _ in range(SAMPLES):
        q = rng.uniform(-2.6, 2.6, kinematics.DOF)
        q[2] = rng.uniform(-3.0, 3.0)
        mine = _fk(chain, dict(zip(kinematics.JOINT_NAMES, q)))
        reference = kinematics.forward(q)
        expected_pos = kinematics.FIXED_BASE_ROT @ reference[:3, 3]
        expected_rot = kinematics.FIXED_BASE_ROT @ reference[:3, :3]
        worst_pos = max(worst_pos, float(np.linalg.norm(mine[:3, 3] - expected_pos)))
        delta = expected_rot @ mine[:3, :3].T
        cosine = max(-1.0, min(1.0, (float(np.trace(delta)) - 1.0) / 2.0))
        worst_rot = max(worst_rot, math.degrees(math.acos(cosine)))
    print(
        f"[2] 正解对拍 {SAMPLES} 组：位置最大偏差 {worst_pos * 1000:.4f} mm，"
        f"姿态最大偏差 {worst_rot:.4f}°"
    )
    if worst_pos > 1e-4:
        failures.append(f"URDF 正解位置偏差 {worst_pos * 1000:.4f} mm 超过 0.1 mm")
    if worst_rot > 0.01:
        failures.append(f"URDF 正解姿态偏差 {worst_rot:.4f}° 超过 0.01°")

    # ---- 3. 链结构：1 段臂座固定 + 6 个关节 + 3 段工具，顺序固定 ----
    expected_chain = (
        ["arm_base_to_ik_joint"]
        + list(kinematics.JOINT_NAMES)
        + ["rg2_mount_joint", "rg2_face_joint", "pinch_joint"]
    )
    actual_chain = [info["name"] for info in chain]
    if actual_chain != expected_chain:
        failures.append(f"关节链与预期不符：{actual_chain}")
    moving = sum(1 for info in chain if info["type"] != "fixed")
    print(f"[3] 关节链 {len(chain)} 节（{moving} 个运动关节），顺序与 kinematics 一致")

    if failures:
        print("-" * 62)
        for item in failures:
            print(f"[FAIL] {item}")
        return 1
    print("-" * 62)
    print("结论：TF 的 URDF 与 mm_arm.kinematics 逐点一致。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
