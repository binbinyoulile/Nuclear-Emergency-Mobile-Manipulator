"""腕部 D435i 自检：观测位能不能拍到目标、视觉有没有偷看真值。

用法：
    D:\\Python313\\python.exe scripts\\selfcheck_camera.py

做的事（全部打印数字 + 存一张拼图 docs/screenshots/selfcheck_camera.png）：
    1. 把一号车摆到观测位（车体中心 y=CAR1_SEARCH_STOP[1]，车头朝北），物体摆到目标区，
       渲染 d435i 的 RGB 与深度，跑与正式任务同一套 `detect_steel_target`。
    2. 打印相机在世界系的位置/光轴、到目标的距离、镜头视场在目标距离上的覆盖尺寸，
       以及目标在图像上的像素尺度——回答"2.1 m 外到底看得见吗"。
    3. 反证 A：只改 qpos 里的真值、不重渲染，再检测一次。结果若逐位不变，
       说明检测函数根本没读真值（作弊的话会跟着变）。
    4. 反证 B：把物体真的挪 80 mm 再重渲染，结果应跟着挪约 80 mm，
       说明它确实在看像素。
    5. 偏航扫描：车头偏 ±20° 时还能不能分割出来。
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

HERE = Path(os.path.abspath(__file__)).resolve().parents[1]
os.environ.setdefault("MOBILE_SCENE_PATH", str(HERE / "dual_car_scene_rg2.xml"))
sys.path.insert(0, str(HERE))

import cv2
import mujoco
import numpy as np
from PIL import Image

import mobile_pick_place as base
import mission_core as mc
import dual_car_pick_place as dcp

OUT = HERE / "docs" / "screenshots"
OUT.mkdir(parents=True, exist_ok=True)
CAM = "d435i"
IMG_H, IMG_W = 480, 640
CENTER_YAW_DEG = np.rad2deg(mc.CAR_START_YAW)


def set_observation_pose(yaw_deg: float, obj_xy: tuple[float, float]) -> None:
    """把一号车摆到观测位、物体摆到指定 xy，然后 forward。"""
    base.setup_initial_state()
    qpos = base.DATA.qpos
    qpos[base.CHASSIS_QADR:base.CHASSIS_QADR + 3] = [
        0.0,
        float(mc.CAR1_SEARCH_STOP[1]),
        0.0,
    ]
    qpos[base.CHASSIS_QADR + 3:base.CHASSIS_QADR + 7] = dcp.yaw_quaternion(
        np.deg2rad(yaw_deg)
    )
    qpos[base.OBJ_QADR:base.OBJ_QADR + 3] = [obj_xy[0], obj_xy[1], mc.OBJECT_Z]
    qpos[base.OBJ_QADR + 3:base.OBJ_QADR + 7] = [1.0, 0.0, 0.0, 0.0]
    base.DATA.qvel[:] = 0.0
    mujoco.mj_forward(base.MODEL, base.DATA)


def camera_geometry() -> dict[str, float | np.ndarray]:
    """读相机世界位姿与镜头参数。"""
    cam_id = mujoco.mj_name2id(base.MODEL, mujoco.mjtObj.mjOBJ_CAMERA, CAM)
    pos = base.DATA.cam_xpos[cam_id].copy()
    mat = base.DATA.cam_xmat[cam_id].reshape(3, 3).copy()
    fovy = np.deg2rad(float(base.MODEL.cam_fovy[cam_id]))
    truth = base.DATA.qpos[base.OBJ_QADR:base.OBJ_QADR + 3].copy()
    forward = -mat[:, 2]
    to_target = truth - pos
    dist = float(np.linalg.norm(to_target))
    return {
        "pos": pos,
        "mat": mat,
        "forward": forward,
        "fovy": fovy,
        "truth": truth,
        "dist": dist,
        "angle_deg": float(
            np.rad2deg(np.arccos(np.clip(forward @ (to_target / dist), -1, 1)))
        ),
    }


def project(world_point: np.ndarray, geo: dict) -> tuple[int, int]:
    """把世界点投影到像素坐标（与 depth_to_world 的约定互逆）。"""
    cam = geo["mat"].T @ (np.asarray(world_point) - geo["pos"])
    depth = -cam[2]
    fy = (IMG_H / 2.0) / np.tan(geo["fovy"] / 2.0)
    u = IMG_W / 2.0 + fy * cam[0] / depth
    v = IMG_H / 2.0 - fy * cam[1] / depth
    return int(round(u)), int(round(v))


def main() -> int:
    print("=" * 72)
    print("自检 1/4：观测位取一帧，看目标在不在画面里")
    print("=" * 72)
    set_observation_pose(CENTER_YAW_DEG, (0.0, 21.0))
    geo = camera_geometry()
    rgb, depth = dcp.get_camera_data()
    truth = geo["truth"].copy()
    estimate = dcp.detect_steel_target(depth, verbose=True)
    if estimate is None:
        print("!! 观测位没分割到目标——先别谈精度，这一步就过不了")
        return 1
    err_mm = float(np.linalg.norm(estimate - truth)) * 1000.0

    half_v = np.tan(geo["fovy"] / 2.0)
    cover_h = 2.0 * geo["dist"] * half_v
    cover_w = cover_h * IMG_W / IMG_H
    rod_px = 0.160 / cover_w * IMG_W
    car1_center_y = float(base.DATA.qpos[base.CHASSIS_QADR + 1])
    car1_nose_y = car1_center_y + 0.912 / 2.0

    print()
    print(f"相机世界坐标        x={geo['pos'][0]:+.3f} y={geo['pos'][1]:+.3f} "
          f"z={geo['pos'][2]:+.3f} m")
    print(f"相机光轴方向        ({geo['forward'][0]:+.3f}, {geo['forward'][1]:+.3f}, "
          f"{geo['forward'][2]:+.3f})，向下倾 {np.rad2deg(np.arcsin(-geo['forward'][2])):.1f}°")
    print(f"相机到目标直线距离  {geo['dist']:.3f} m，偏离光轴 {geo['angle_deg']:.1f}°"
          f"（半视场 {np.rad2deg(geo['fovy']) / 2:.1f}°）")
    print(f"车体中心 y={car1_center_y:.3f} m，车头 y={car1_nose_y:.3f} m，"
          f"目标 y={truth[1]:.3f} m → 车头到目标 {truth[1] - car1_nose_y:.3f} m")
    print(f"该距离处视场覆盖    {cover_w:.2f} m 宽 × {cover_h:.2f} m 高")
    print(f"160 mm 的杆在图上约 {rod_px:.0f} 像素长")
    print(f"视觉结果 x={estimate[0]:+.4f} y={estimate[1]:+.4f}，"
          f"真值 x={truth[0]:+.4f} y={truth[1]:+.4f}，误差 {err_mm:.2f} mm")

    print()
    print("=" * 72)
    print("自检 2/4：反证 A —— 只篡改真值、不重渲染，视觉会不会跟着变")
    print("=" * 72)
    frozen_depth = depth.copy()
    before = dcp.detect_steel_target(frozen_depth, verbose=False).copy()
    base.DATA.qpos[base.OBJ_QADR] += 0.15
    base.DATA.qpos[base.OBJ_QADR + 1] += 0.15
    mujoco.mj_forward(base.MODEL, base.DATA)
    tampered_truth = base.DATA.qpos[base.OBJ_QADR:base.OBJ_QADR + 3].copy()
    after = dcp.detect_steel_target(frozen_depth, verbose=False)
    shift = float(np.linalg.norm(after - before)) * 1000.0
    print(f"真值已被篡改到 x={tampered_truth[0]:+.3f} y={tampered_truth[1]:+.3f}"
          f"（同一帧深度图）")
    print(f"检测结果变化 {shift:.3f} mm —— "
          f"{'未读取真值，判定不是作弊' if shift < 1e-3 else '结果被真值带跑，说明有作弊'}")

    print()
    print("=" * 72)
    print("自检 3/4：反证 B —— 把物体真的挪 80 mm 重渲染，视觉应跟着挪")
    print("=" * 72)
    set_observation_pose(CENTER_YAW_DEG, (0.0, 21.0))
    _, depth_a = dcp.get_camera_data()
    est_a = dcp.detect_steel_target(depth_a, verbose=False).copy()
    set_observation_pose(CENTER_YAW_DEG, (0.0, 21.08))
    _, depth_b = dcp.get_camera_data()
    est_b = dcp.detect_steel_target(depth_b, verbose=False)
    move_mm = (est_b[1] - est_a[1]) * 1000.0
    print(f"物体 y 真挪 +80.0 mm，视觉 y 变化 {move_mm:+.2f} mm "
          f"（{'跟随像素变化，说明定位来自真实渲染' if abs(move_mm - 80.0) < 5.0 else '未跟随，异常'}）")

    print()
    print("=" * 72)
    print("自检 4/4：车头残余偏航对分割的影响")
    print("=" * 72)
    for delta in (-20, -10, 0, 10, 20):
        set_observation_pose(CENTER_YAW_DEG + delta, (0.0, 21.0))
        geo_d = camera_geometry()
        _, depth_d = dcp.get_camera_data()
        est_d = dcp.detect_steel_target(depth_d, verbose=False)
        if est_d is None:
            print(f"  偏航 {delta:+d}°: 分割失败")
        else:
            e = float(np.linalg.norm(est_d - geo_d["truth"])) * 1000.0
            print(f"  偏航 {delta:+d}°: 成功，误差 {e:5.2f} mm，"
                  f"相机偏轴 {geo_d['angle_deg']:4.1f}°")

    # ---- 出图 -----------------------------------------------------------
    set_observation_pose(CENTER_YAW_DEG, (0.0, 21.0))
    geo = camera_geometry()
    rgb, depth = dcp.get_camera_data()
    estimate = dcp.detect_steel_target(depth, verbose=False)

    annot = rgb.copy()
    for point, color in ((geo["truth"], (255, 60, 60)), (estimate, (60, 255, 60))):
        u, v = project(point, geo)
        cv2.drawMarker(annot, (u, v), color, cv2.MARKER_CROSS, 22, 2)

    # 目标在画面里只有几十像素，全图看不出来：以它为中心裁一块放大，才是"能不能拍到"的证据。
    cu, cv_ = project(geo["truth"], geo)
    half_u, half_v = 64, 48          # 4:3 裁切，放大 5 倍后正好一张 640×480 的格位
    u0, u1 = max(cu - half_u, 0), min(cu + half_u, IMG_W)
    v0, v1 = max(cv_ - half_v, 0), min(cv_ + half_v, IMG_H)
    zoom = 5
    crop_rgb = cv2.resize(rgb[v0:v1, u0:u1], (IMG_W, IMG_H),
                          interpolation=cv2.INTER_NEAREST)
    crop_annot = cv2.resize(annot[v0:v1, u0:u1], (IMG_W, IMG_H),
                            interpolation=cv2.INTER_NEAREST)
    crop_depth = depth[v0:v1, u0:u1]
    lo, hi = float(crop_depth.min()), float(crop_depth.max())
    norm = ((crop_depth - lo) / max(hi - lo, 1e-6) * 255.0).astype(np.uint8)
    crop_depth_img = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)[:, :, ::-1]
    crop_depth_img = cv2.resize(crop_depth_img, (IMG_W, IMG_H),
                                interpolation=cv2.INTER_NEAREST)

    full = rgb.copy()
    cv2.rectangle(full, (u0, v0), (u1, v1), (255, 255, 255), 1)

    # 第三人称：车 + 目标 + 相机位置（绿点）
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [0.0, 20.0, 0.45]
    cam.distance = 4.2
    cam.azimuth = 118.0
    cam.elevation = -22.0
    with mujoco.Renderer(base.MODEL, height=IMG_H, width=IMG_W) as renderer:
        renderer.update_scene(base.DATA, camera=cam)
        dcp._set_scene_geom(renderer._scene, geo["pos"], np.array([0.1, 1.0, 0.2, 1.0]))
        layout = renderer.render()

    tiles = [
        (f"camera rgb 640x480  (white box = {2 * half_u}x{2 * half_v} px crop)", full),
        (f"crop x{zoom}: the white bar is the rod (red=truth / green=vision)", crop_annot),
        (f"depth crop of the same area ({lo:.2f}-{hi:.2f} m)", crop_depth_img),
        ("third person: green dot = d435i", layout),
    ]
    sheet = Image.new("RGB", (IMG_W * 2, IMG_H * 2), (16, 16, 16))
    for index, (title, img) in enumerate(tiles):
        tile = np.ascontiguousarray(img)
        cv2.putText(tile, title, (10, IMG_H - 12), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(tile, title, (10, IMG_H - 12), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (255, 255, 255), 1, cv2.LINE_AA)
        sheet.paste(Image.fromarray(tile), ((index % 2) * IMG_W, (index // 2) * IMG_H))
    out_path = OUT / "selfcheck_camera.png"
    sheet.save(out_path)
    print(f"\n拼图已存：{out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
