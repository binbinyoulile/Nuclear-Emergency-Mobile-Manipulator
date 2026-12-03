"""把 ``mm_arm.kinematics`` 的正逆解与 MuJoCo 模型逐点对拍。

为什么必须对拍
--------------
真机驱动的逆解是一份**独立实现**（纯 numpy，不依赖 MuJoCo）。只要连杆链里任何一个
数字或四元数写错，它就会安静地算出一个偏几厘米的关节角——机械臂照常走过去，只是
每次都差一点。这种错在仿真里永远暴露不了（仿真根本不用这份代码），必须拿模型当基准
正面比。

三组断言
--------
1. **正解**：随机 200 组关节角，本模块 ``forward()`` 的 pinch 位置/姿态与 MuJoCo 的
   ``site_xpos`` / ``site_xmat`` 逐点比，位置 < 0.1 mm、姿态 < 0.01°；
2. **往返**：随机 50 个可达目标位姿，``inverse()`` 解出来后正解的残差 < 1 mm，且关节角
   在限位内；
3. **限位**：越界关节角必须被判非法（不是悄悄夹住）。

依赖：``mujoco``（Windows 上直接用 ``D:\\Python313\\python.exe`` 跑），**不依赖 ROS**。
模型路径必须走 ASCII 软链接 ``D:\\robot_mobile``（MuJoCo 读不了中文路径）。

用法::

    D:\\Python313\\python.exe scripts/check_arm_kinematics.py

重要性等级：A（真机逆解的唯一验收依据）。
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
sys.path.insert(0, str(PROJECT / "ros2_ws" / "src" / "mm_arm"))

import mujoco  # noqa: E402

from mm_arm import kinematics  # noqa: E402

SCENE = PROJECT / "dual_car_scene_rg2.xml"
SITE = kinematics.__name__ and "pinch"


def _model_path() -> Path:
    """返回 MuJoCo 能打开的 ASCII 路径（中文目录走已有软链接）。"""
    candidate = Path("D:/robot_mobile/dual_car_scene_rg2.xml")
    if candidate.is_file():
        return candidate
    return SCENE


def _site_handles(model, data):
    """找到 pinch 站点、它所在的 base 体，以及六个关节的 qpos 地址。

    注意：``site_xpos`` 是**世界系**，而 :func:`mm_arm.kinematics.forward` 返回的是
    **臂座系**。两者之间差一个 ``base`` 体的位姿，必须显式换算，否则差的就是整车高度
    （实测差 1.9 m，正好是车顶 + 臂座的高度）。
    """
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "pinch")
    if site_id < 0:
        raise SystemExit("模型里找不到 site 'pinch'")
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base")
    if base_id < 0:
        raise SystemExit("模型里找不到 body 'base'")
    addresses = []
    for name in kinematics.JOINT_NAMES:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id < 0:
            raise SystemExit(f"模型里找不到关节 {name}")
        addresses.append(int(model.jnt_qposadr[joint_id]))
    return site_id, base_id, addresses


def _pose_in_base(data, site_id: int, base_id: int) -> np.ndarray:
    """把世界系的 site 位姿换算到臂座系，返回 4×4。"""
    base_rot = data.xmat[base_id].reshape(3, 3)
    base_pos = data.xpos[base_id]
    out = np.eye(4)
    out[:3, :3] = base_rot.T @ data.site_xmat[site_id].reshape(3, 3)
    out[:3, 3] = base_rot.T @ (data.site_xpos[site_id] - base_pos)
    return out


def main() -> int:
    """跑三组断言；全部通过返回 0。"""
    path = _model_path()
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    site_id, base_id, addresses = _site_handles(model, data)

    rng = np.random.default_rng(20261203)
    failures: list[str] = []

    # ---- 1. 正解对拍 ----
    worst_pos = 0.0
    worst_rot = 0.0
    for _ in range(200):
        q = rng.uniform(-2.6, 2.6, kinematics.DOF)
        q[2] = rng.uniform(-3.0, 3.0)
        data.qpos[:] = model.qpos0
        for value, address in zip(q, addresses):
            data.qpos[address] = value
        mujoco.mj_forward(model, data)
        reference = _pose_in_base(data, site_id, base_id)
        mine = kinematics.forward(q)
        worst_pos = max(worst_pos, float(np.linalg.norm(mine[:3, 3] - reference[:3, 3])))
        delta = reference[:3, :3] @ mine[:3, :3].T
        cosine = max(-1.0, min(1.0, (float(np.trace(delta)) - 1.0) / 2.0))
        worst_rot = max(worst_rot, math.degrees(math.acos(cosine)))
    print(f"[1] 正解对拍 200 组：位置最大偏差 {worst_pos * 1000:.4f} mm，"
          f"姿态最大偏差 {worst_rot:.4f}°")
    if worst_pos > 1e-4:
        failures.append(f"正解位置偏差 {worst_pos * 1000:.4f} mm 超过 0.1 mm")
    if worst_rot > 0.01:
        failures.append(f"正解姿态偏差 {worst_rot:.4f}° 超过 0.01°")

    # ---- 2. 往返（用 MuJoCo 正解出来的位姿当目标）----
    worst_ik = 0.0
    bad = 0
    for _ in range(50):
        q0 = rng.uniform(-2.2, 2.2, kinematics.DOF)
        q0[2] = rng.uniform(-2.6, 2.6)
        data.qpos[:] = model.qpos0
        for value, address in zip(q0, addresses):
            data.qpos[address] = value
        mujoco.mj_forward(model, data)
        reference = _pose_in_base(data, site_id, base_id)
        target_pos = reference[:3, 3].copy()
        target_rot = reference[:3, :3].copy()
        q, error = kinematics.inverse(target_pos, target_rot, seed=q0)
        worst_ik = max(worst_ik, error)
        ok, why = kinematics.within_limits(q)
        if error > 1e-3 or not ok:
            bad += 1
            if bad <= 3:
                print(f"    残差 {error * 1000:.2f} mm，限位 {ok}（{why}）")
    print(f"[2] 往返 50 组：最大残差 {worst_ik * 1000:.3f} mm，失败 {bad} 组")
    if worst_ik > 1e-3:
        failures.append(f"逆解残差 {worst_ik * 1000:.3f} mm 超过 1 mm")
    if bad:
        failures.append(f"{bad} 组逆解失败")

    # ---- 3. 限位 ----
    ok, why = kinematics.within_limits([0.0, 0.0, 0.0, 0.0, 0.0, 7.0])
    print(f"[3] 越界判定：{ok} / {why}")
    if ok:
        failures.append("7.0 rad 的 wrist_3 没有被判越界")
    ok_normal, _ = kinematics.within_limits([0.0, -1.0, 0.5, 0.0, 0.0, 0.0])
    if not ok_normal:
        failures.append("正常关节角被判越界")

    print("-" * 62)
    if failures:
        print(f"结论：{len(failures)} 项未通过")
        for item in failures:
            print(f"  [FAIL] {item}")
        return 1
    print("结论：3 项全部通过——真机逆解与 MuJoCo 模型一致。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
