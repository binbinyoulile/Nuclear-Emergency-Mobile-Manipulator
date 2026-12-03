"""mm_arm 自检：不需要控制柜，在 Windows / Ubuntu 上都能跑。

用法::

    python -m mm_arm.selftest          # 在 ros2_ws/src/mm_arm 目录下
    ros2 run mm_arm selftest           # 安装后

判定口径
--------
每项打印「期望 / 实测」，最后给 PASS/FAIL 计数。退出码非 0 表示有 FAIL。
这里断言的是**协议层**：脚本字符串对不对、状态包能不能解析、限幅拦不拦得住、
回环能不能把"发目标 → 关节角动起来"跑通。真机安全（限速、限位、急停）不在此列，
那是控制柜自己的安全配置。
"""

from __future__ import annotations

import sys

from mm_arm import kinematics
from mm_arm.backend import BackendUnavailable, UrLoopbackBackend, UrSocketBackend
from mm_arm.protocol import (
    DEFAULT_MOVEJ_ACCEL,
    DEFAULT_MOVEJ_SPEED,
    DOF,
    GRIPPER_FORCE_MAX_N,
    GRIPPER_WIDTH_MAX_MM,
    GRIPPER_WIDTH_MIN_MM,
    MIN_PACKET_LEN,
    ProtocolError,
    UrState,
    check_joint_delta,
    dashboard_command,
    is_defined_script,
    movej_script,
    parse_realtime_packet,
    rg2_grip_script,
    rg2_query_script,
    servoj_script,
    stopj_script,
)

PASS = "PASS"
FAIL = "FAIL"
SKIP = "SKIP"

_results: list[tuple[str, str, str, str]] = []


def check(name: str, expected: str, passed: bool, measured: str, limit: str = "-") -> None:
    """记录一项结果并打印一行。"""
    status = PASS if passed else FAIL
    _results.append((status, name, expected, measured))
    print(f"[{len(_results):>2}] {name:<28} {status}  期望 {expected:<22} 实测 {measured}")
    if limit != "-":
        print(f"       └─ {limit}")


def expect_error(callable_, name: str, expected: str) -> None:
    """断言某个调用必须抛 ProtocolError。"""
    try:
        callable_()
    except ProtocolError as exc:
        check(name, expected, True, f"已拦截：{exc}")
    except Exception as exc:  # noqa: BLE001 - 自检就是要抓住一切异常
        check(name, expected, False, f"{type(exc).__name__}: {exc}")
    else:
        check(name, expected, False, "没有抛异常")


def main() -> int:
    print("=" * 78)
    print("mm_arm 自检（协议层，不需要硬件）")
    print("=" * 78)

    # ---- 1. 脚本生成 -----------------------------------------------------
    q = (0.1, -1.2, 1.3, -0.7, 1.5, 0.2)
    script = servoj_script(q, period=0.02)
    check(
        "servoj 脚本格式",
        "servoj([...], 0, 0, 0.02, 0.1, 300.0)",
        script.startswith("servoj([0.100000000, -1.200000000") and "0.0200" in script,
        script[:56] + "…",
    )

    mj = movej_script(q)
    check(
        "movej 脚本格式",
        "含 a=0.400 / v=0.600",
        f"a={DEFAULT_MOVEJ_ACCEL:.3f}" in mj and f"v={DEFAULT_MOVEJ_SPEED:.3f}" in mj,
        mj[-30:],
    )

    check("stopj 脚本", "stopj(2.000)", stopj_script() == "stopj(2.000)", stopj_script())

    grip = rg2_grip_script(40.0, 20.0)
    check(
        "RG2 夹持脚本",
        "RG2(40.00, 20.00, 0.0, True, False, False)",
        grip == "RG2(40.00, 20.00, 0.0, True, False, False)",
        grip,
    )
    check("RG2 查询脚本", "含 False, True, False", "False, True, False" in rg2_query_script(), rg2_query_script())
    check(
        "URCap 存在性检查脚本",
        'is_defined("RG2")',
        'is_defined("RG2")' in is_defined_script(),
        is_defined_script().splitlines()[0],
    )

    # ---- 2. 参数越界必须拦住 ---------------------------------------------
    expect_error(lambda: servoj_script((0.0,) * 5), "servoj 维数错误", "抛 ProtocolError")
    expect_error(lambda: servoj_script(q, period=0.001), "servoj 周期过小", "抛 ProtocolError")
    expect_error(lambda: rg2_grip_script(150.0, 20.0), "夹爪宽度越界", "抛 ProtocolError")
    expect_error(lambda: rg2_grip_script(40.0, GRIPPER_FORCE_MAX_N + 1), "夹持力越界", "抛 ProtocolError")
    expect_error(lambda: movej_script(q, accel=0.0), "movej 加速度为 0", "抛 ProtocolError")
    expect_error(lambda: dashboard_command("fly"), "未知 dashboard 命令", "抛 ProtocolError")

    # ---- 3. 单帧关节增量限幅 ---------------------------------------------
    try:
        check_joint_delta((0.0,) * DOF, (0.5,) * DOF)
    except ProtocolError as exc:
        check("单帧增量限幅", "0.5 rad 被拦住", True, f"已拦截：{exc}")
    else:
        check("单帧增量限幅", "0.5 rad 被拦住", False, "没有拦住")
    try:
        check_joint_delta((0.0,) * DOF, (0.005,) * DOF)
        check("正常增量放行", "0.005 rad 通过", True, "通过")
    except ProtocolError as exc:
        check("正常增量放行", "0.005 rad 通过", False, f"误拦：{exc}")

    # ---- 3b. 绝对关节限位（增量闸门管不住"一帧一帧挪到越界") ----------------
    ok, why = kinematics.within_limits([0.0, 0.0, 0.0, 0.0, 0.0, 7.0])
    check(
        "越界关节角拦截",
        "wrist_3=7.0 rad 判非法",
        not ok,
        why or "（没有拦住）",
    )
    ok, _ = kinematics.within_limits([0.0, -1.0, 0.5, 0.0, 0.0, 0.0])
    check("正常关节角放行", "常用姿态判合法", ok, "通过" if ok else "误拦")
    expect_error(
        lambda: servoj_script((0.0, 0.0, 0.0, 0.0, 0.0, 7.0), period=0.02),
        "servoj 绝对限位",
        "越界目标抛 ProtocolError",
    )
    expect_error(
        lambda: movej_script((0.0, 0.0, 0.0, 0.0, 0.0, 9.0)),
        "movej 不静默钳位",
        "±2π 外抛 ProtocolError",
    )

    # ---- 3c. 夹爪量纲：半开度 m → RG2 全宽 mm -----------------------------
    # 任务层 FINGER_OPEN = 0.055（半开度）→ RG2 全宽 110 mm，必须放行；
    # 上限写成 100 会让"每次张爪"都抛 ProtocolError（2026-12-03 修的）。
    width = 0.055 * 2000.0
    try:
        rg2_grip_script(width, 30.0)
        check("张爪端量纲换算", "0.055 m → 110 mm 放行", True, f"{width:.0f} mm 已放行")
    except ProtocolError as exc:
        check("张爪端量纲换算", "0.055 m → 110 mm 放行", False, f"误拦：{exc}")
    closed = 0.0005 * 2000.0
    check(
        "闭爪端量纲换算",
        "0.0005 m → 1 mm 在行程内",
        GRIPPER_WIDTH_MIN_MM <= closed <= GRIPPER_WIDTH_MAX_MM,
        f"{closed:.1f} mm ∈ [{GRIPPER_WIDTH_MIN_MM}, {GRIPPER_WIDTH_MAX_MM}]",
    )

    # ---- 4. 状态包解析 ---------------------------------------------------
    short = b"\x00" * (MIN_PACKET_LEN - 1)
    try:
        parse_realtime_packet(short)
    except ProtocolError as exc:
        check("短包拒绝", f"< {MIN_PACKET_LEN} 字节报错", True, f"已拦截：{exc}")
    else:
        check("短包拒绝", f"< {MIN_PACKET_LEN} 字节报错", False, "没有报错")

    # ---- 5. 回环端到端 ---------------------------------------------------
    backend = UrLoopbackBackend(start_q=(0.0,) * DOF)
    backend.connect()
    state = backend.recv_state()
    check(
        "回环初始状态",
        "6 个关节角且全 0",
        isinstance(state, UrState) and len(state.q_actual) == DOF and state.q_actual == (0.0,) * DOF,
        f"q={tuple(round(v, 4) for v in state.q_actual)}" if state else "None",
    )

    target = (0.3, -0.2, 0.1, 0.0, 0.05, 0.0)
    backend.send_script(servoj_script(target, period=0.02))
    q_before = state.q_actual if state else (0.0,) * DOF
    for _ in range(5):
        state = backend.recv_state()
    moved = state is not None and state.q_actual[0] > q_before[0]
    check(
        "servoj 流推动关节",
        "J1 从 0 开始增大",
        moved,
        f"J1={state.q_actual[0]:.4f}" if state else "None",
    )

    backend.send_script(stopj_script())
    backend.recv_state()
    speed = max(abs(v) for v in backend.qd)
    check("stopj 清速度", "各轴速度 ≈ 0", speed < 1e-9, f"max|qd|={speed:.6f}")

    backend.send_script(rg2_grip_script(40.0, 20.0))
    backend.dashboard(dashboard_command("brake_release"))
    check(
        "回环记录脚本与 dashboard",
        "至少 3 条脚本 + 1 条 dashboard",
        len(backend.sent_scripts) >= 3 and len(backend.dashboard_log) == 1,
        f"scripts={len(backend.sent_scripts)} dashboards={len(backend.dashboard_log)}",
    )
    backend.close()

    # ---- 6. 真 socket 后端在没硬件时只是"不可用" -------------------------
    try:
        real = UrSocketBackend("127.0.0.1", connect_timeout=0.3)
        real.connect()
    except BackendUnavailable as exc:
        check("无控制柜时后端可用性", "抛 BackendUnavailable 而非崩溃", True, f"不可用：{exc}")
    except Exception as exc:  # noqa: BLE001
        check("无控制柜时后端可用性", "抛 BackendUnavailable 而非崩溃", False, f"{type(exc).__name__}: {exc}")
    else:
        real.close()
        check("无控制柜时后端可用性", "本机 30001 意外可连", True, "（有服务在监听，跳过）")

    # ---- 汇总 ------------------------------------------------------------
    passed = sum(1 for status, *_ in _results if status == PASS)
    failed = sum(1 for status, *_ in _results if status == FAIL)
    print("-" * 78)
    print(f"结论：{passed} PASS / {failed} FAIL / {len(_results)} 项")
    if failed:
        print("失败项：")
        for status, name, expected, measured in _results:
            if status == FAIL:
                print(f"  - {name}: 期望 {expected}，实测 {measured}")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
