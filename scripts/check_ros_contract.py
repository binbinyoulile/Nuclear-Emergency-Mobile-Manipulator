"""校验 ROS 话题/服务的发布者与订阅者是否对得上（纯静态，不需要 ROS、不需要硬件）。

为什么要有这个脚本
------------------
2026-12-03 的审计发现：真机侧两条链路**一次都不会通**——任务层往
``/car1/gripper/command`` 发 ``mm_msgs/GripperCommand``，``mm_arm`` 却在
``/car1/arm/gripper_command`` 上收 ``std_msgs/Float64MultiArray``；底盘同理
（任务层发 ``mm_msgs/WheelCommand``，``mm_base`` 收 ``Twist``）。
两边各自都能跑，单看任何一个文件都挑不出毛病，只有把**发布端与订阅端放在一起看**
才暴露。人工回顾从来不做这件事，所以做成脚本。

检查内容
--------
1. 同一话题上，**发布者与订阅者的消息类型必须一致**；
2. 契约表里声明的话题必须真的有人发、有人收（防止改名只改一边）；
3. 同一个话题出现多处声明时，类型不一致即报错；
4. 订阅了但全仓库无人发布（会永远收不到数据）也报错——**真机上这是静默失效**。

已知不做的事
------------
- 不解析 launch 里的 ``remap``（本仓库目前没有 remap，加了要在此处补）；
- 不判断 QoS 是否兼容（RELIABLE/VOLATILE 混用在 rclpy 里只是警告）；
- 不推断 ``f'/{name}/...'`` 之外的运行期拼接。

用法::

    python scripts/check_ros_contract.py
    python scripts/check_ros_contract.py --verbose

重要性等级：A（真机链路是否接通，此前没有任何自动检查）。
"""

from __future__ import annotations

import argparse
import ast
import sys
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
SRC = PROJECT / "ros2_ws" / "src"

#: 车名。``f"/{name}/wheel_command"`` 这类 f-string 逐个展开。
CAR_NAMES = ("car1", "car2")

#: 契约表：(话题, 期望类型, 发布包, 订阅包)。
#:
#: 这张表是**规范**，不是现状快照：代码与它不符就要改代码，或者先改表并说明理由。
#: 类型写 ``模块/符号``，与 import 一致。
CONTRACT: tuple[tuple[str, str, tuple[str, ...], tuple[str, ...]], ...] = (
    # —— 底盘 ——
    ("/{n}/wheel_command", "mm_msgs/WheelCommand", ("mm_mission",), ("mm_sim", "mm_base")),
    ("/{n}/odom", "nav_msgs/Odometry", ("mm_sim", "mm_base"), ("mm_mission",)),
    ("/{n}/joint_states", "sensor_msgs/JointState", ("mm_sim", "mm_base"), ("mm_mission",)),
    ("/{n}/obstacle_summary", "mm_msgs/ObstacleSummary", ("mm_sim",), ("mm_mission",)),
    # 真机侧由 mm_perception 的 lidar_summary 发布同一个话题，但它的名字是
    # 按 ``output_topic`` 参数在运行期拼的（``f"/{car}/obstacle_summary{suffix}"``），
    # 静态看不到，所以上面只要求 mm_sim。这条差异由 docs/can_driver.md 与
    # mm_perception 自己的自检覆盖。
    # —— 机械臂与夹爪 ——
    ("/car1/arm/joint_command", "std_msgs/Float64MultiArray", ("mm_mission",), ("mm_sim", "mm_arm")),
    ("/car1/arm/joint_states", "sensor_msgs/JointState", ("mm_sim", "mm_arm"), ("mm_mission",)),
    ("/car1/gripper/command", "mm_msgs/GripperCommand", ("mm_mission",), ("mm_sim", "mm_arm")),
    ("/car1/gripper/state", "mm_msgs/GripperState", ("mm_sim", "mm_arm"), ("mm_mission",)),
    # —— 感知 ——
    ("/perception/target", "mm_msgs/TargetEstimate", ("mm_perception",), ("mm_mission",)),
    ("/car1/camera/color/image_raw", "sensor_msgs/Image", ("mm_sim",), ("mm_perception",)),
    ("/car1/camera/aligned_depth_to_color/image_raw", "sensor_msgs/Image", ("mm_sim",), ("mm_perception",)),
    ("/car1/camera/color/camera_info", "sensor_msgs/CameraInfo", ("mm_sim",), ("mm_perception",)),
    # —— 仿真专用（真机上由对应真机节点替代，见 docs/real_machine_gap.md）——
    ("/clock", "rosgraph_msgs/Clock", ("mm_sim",), ("mm_mission",)),
    ("/car1/lidar/ignore_peer", "std_msgs/Bool", ("mm_mission",), ("mm_sim",)),
)

#: 服务契约：(服务名, 类型, 提供包, 调用包)。
SERVICE_CONTRACT: tuple[tuple[str, str, tuple[str, ...], tuple[str, ...]], ...] = (
    ("/car1/arm/solve_ik", "mm_msgs/SolveIK", ("mm_sim", "mm_arm"), ("mm_mission",)),
    ("/car1/camera/capture", "std_srvs/Trigger", ("mm_sim",), ("mm_mission",)),
    ("/car1/arm/stop", "std_srvs/Trigger", ("mm_arm",), ("mm_mission",)),
)


#: 允许"只有订阅方、没有发布方"的话题。
#:
#: 这些都是**外部入口**——真机现场由遥控器/操作员/另一个进程发，仓库里不该有发布者。
#: 出现在这里必须写清理由，否则就是真·断链。
SUBSCRIBER_ONLY_OK: dict[str, str] = {
    "/cmd_vel": "mm_base 的遥控调试入口（enable_twist:=true 才订阅），由操作员的遥控节点发",
}


@dataclass(frozen=True)
class Endpoint:
    """一处 ROS 端点声明。

    参数：
        package: 所在包名（``ros2_ws/src`` 下一级目录）。
        file: 相对仓库根的路径。
        line: 行号。
        kind: ``pub`` / ``sub`` / ``srv`` / ``cli``。
        scope: ``topic`` 或 ``service``。
        name: 展开后的名字。
        type_name: ``模块/符号``；解析不出时为 ``?``。
    """

    package: str
    file: str
    line: int
    kind: str
    scope: str
    name: str
    type_name: str

    @property
    def where(self) -> str:
        return f"{self.file}:{self.line}"


def _imports(tree: ast.Module) -> dict[str, str]:
    """收集 ``符号 -> 模块`` 映射，用于把 ``GripperCommand`` 还原成 ``mm_msgs``。

    参数：
        tree: 解析后的语法树。
    返回：
        dict；同名冲突时后出现的覆盖前者（本仓库没有冲突）。
    """
    mapping: dict[str, str] = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            module = (node.module or "").split(".")[0]
            for alias in node.names:
                mapping[alias.asname or alias.name] = module
        elif isinstance(node, ast.Import):
            for alias in node.names:
                root = alias.name.split(".")[0]
                mapping[alias.asname or root] = root
    return mapping


def _expand(text: str) -> list[str]:
    """把 ``f'/{name}/x'`` 展开成每台车一条。

    参数：
        text: 话题名字面量（f-string 已由 ``ast.unparse`` 还原成源码形式）。
    返回：
        展开后的名字列表。
    """
    if "{n}" in text:
        return [text.replace("{n}", car) for car in CAR_NAMES]
    if "car1" in text or "car2" in text or text.startswith("/"):
        return [text]
    return [text]


def _stringify(node: ast.AST) -> str:
    """把话题名参数还原成字符串；f-string 用 ``{n}`` 归一化车名。"""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        name = node.value
        for car in CAR_NAMES:
            name = name.replace(car, "{n}")
        return name
    if isinstance(node, ast.JoinedStr):
        parts: list[str] = []
        for value in node.values:
            if isinstance(value, ast.Constant):
                parts.append(str(value.value))
            else:
                parts.append("{n}")
        return "".join(parts)
    if isinstance(node, ast.Name):
        return f"<{node.id}>"
    return ast.unparse(node)


def _type_name(node: ast.AST | None, imports: dict[str, str]) -> str:
    """把类型参数还原成 ``模块/符号``。"""
    if node is None:
        return "?"
    if isinstance(node, ast.Name):
        symbol = node.id
    elif isinstance(node, ast.Attribute):
        return ast.unparse(node)
    else:
        return ast.unparse(node)
    module = imports.get(symbol)
    return f"{module}/{symbol}" if module else symbol


def collect() -> tuple[list[Endpoint], list[Endpoint]]:
    """扫描全部 ROS 包，抽出话题与服务端点。

    返回：
        (话题端点, 服务端点)。
    """
    topics: list[Endpoint] = []
    services: list[Endpoint] = []
    for path in sorted(SRC.rglob("*.py")):
        if "__pycache__" in path.parts:
            continue
        try:
            tree = ast.parse(path.read_text(encoding="utf-8"))
        except SyntaxError:
            continue
        relative = path.relative_to(PROJECT)
        package = path.relative_to(SRC).parts[0]
        imports = _imports(tree)
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            func = node.func
            attr = getattr(func, "attr", None)
            if attr not in (
                "create_publisher",
                "create_subscription",
                "create_service",
                "create_client",
            ):
                continue
            args = node.args
            if len(args) < 2:
                continue
            kind = {
                "create_publisher": "pub",
                "create_subscription": "sub",
                "create_service": "srv",
                "create_client": "cli",
            }[attr]
            scope = "service" if kind in ("srv", "cli") else "topic"
            type_name = _type_name(args[0], imports)
            for name in _expand(_stringify(args[1])):
                endpoint = Endpoint(
                    package=package,
                    file=str(relative),
                    line=node.lineno,
                    kind=kind,
                    scope=scope,
                    name=name,
                    type_name=type_name,
                )
                (services if scope == "service" else topics).append(endpoint)
    return topics, services


def _check_group(
    endpoints: list[Endpoint],
    title: str,
    problems: list[str],
    verbose: bool,
) -> None:
    """校验一组端点的类型一致性与收发配对。"""
    by_name: dict[str, list[Endpoint]] = {}
    for endpoint in endpoints:
        if endpoint.name.startswith("<"):
            # 由参数（launch/ROS param）决定的运行期话题，静态看不见具体值，跳过。
            continue
        by_name.setdefault(endpoint.name, []).append(endpoint)

    for name, group in sorted(by_name.items()):
        types = {e.type_name for e in group}
        if len(types) > 1:
            detail = "；".join(f"{e.where} {e.kind}={e.type_name}" for e in group)
            problems.append(f"{title} {name} 类型不一致：{detail}")
            continue
        publishers = [e for e in group if e.kind in ("pub", "srv")]
        subscribers = [e for e in group if e.kind in ("sub", "cli")]
        if not publishers and subscribers:
            if name in SUBSCRIBER_ONLY_OK:
                if verbose:
                    print(f"  [提示] {name} 只订阅（外部入口）：{SUBSCRIBER_ONLY_OK[name]}")
                continue
            where = ", ".join(e.where for e in subscribers)
            problems.append(f"{title} {name} 只有订阅方没有发布方（{where}），真机上会永远收不到数据")
        if publishers and not subscribers and verbose:
            print(f"  [提示] {title} {name} 只发布无人订阅（可能是给 rviz/录包用）")
        if verbose:
            who = "、".join(f"{e.package}:{e.kind}" for e in group)
            print(f"  {name:52s} {group[0].type_name:34s} {who}")


def check_contract(
    topics: list[Endpoint], services: list[Endpoint], problems: list[str]
) -> None:
    """按契约表逐条核对「谁发谁收」。"""
    topic_map: dict[str, list[Endpoint]] = {}
    for endpoint in topics:
        topic_map.setdefault(endpoint.name, []).append(endpoint)
    service_map: dict[str, list[Endpoint]] = {}
    for endpoint in services:
        service_map.setdefault(endpoint.name, []).append(endpoint)

    for raw, type_name, publishers, subscribers in CONTRACT:
        for name in _expand(raw):
            group = topic_map.get(name, [])
            actual_pub = {e.package for e in group if e.kind == "pub"}
            actual_sub = {e.package for e in group if e.kind == "sub"}
            if not group:
                problems.append(f"契约话题 {name} 在代码里完全不存在")
                continue
            kinds = {e.type_name for e in group}
            if kinds != {type_name}:
                problems.append(f"契约话题 {name} 类型应为 {type_name}，实际 {sorted(kinds)}")
            for need in publishers:
                if need not in actual_pub:
                    problems.append(f"契约要求 {need} 发布 {name}，实际没有")
            for need in subscribers:
                if need not in actual_sub:
                    problems.append(f"契约要求 {need} 订阅 {name}，实际没有")

    for raw, type_name, providers, callers in SERVICE_CONTRACT:
        group = service_map.get(raw, [])
        actual_srv = {e.package for e in group if e.kind == "srv"}
        actual_cli = {e.package for e in group if e.kind == "cli"}
        if not group:
            problems.append(f"契约服务 {raw} 在代码里完全不存在")
            continue
        kinds = {e.type_name for e in group}
        if kinds != {type_name}:
            problems.append(f"契约服务 {raw} 类型应为 {type_name}，实际 {sorted(kinds)}")
        for need in providers:
            if need not in actual_srv:
                problems.append(f"契约要求 {need} 提供 {raw}，实际没有")
        for need in callers:
            if need not in actual_cli:
                problems.append(f"契约要求 {need} 调用 {raw}，实际没有")


def main() -> int:
    """入口；全部通过返回 0，否则 1。"""
    parser = argparse.ArgumentParser(description="ROS 话题/服务契约静态校验")
    parser.add_argument("--verbose", action="store_true", help="逐条打印端点")
    args = parser.parse_args()

    if not SRC.is_dir():
        print(f"找不到 ROS 源码目录：{SRC}")
        return 2

    topics, services = collect()
    problems: list[str] = []

    if args.verbose:
        print("=== 话题端点 ===")
    _check_group(topics, "话题", problems, args.verbose)
    if args.verbose:
        print("=== 服务端点 ===")
    _check_group(services, "服务", problems, args.verbose)

    check_contract(topics, services, problems)

    total = len(topics) + len(services)
    print(f"\n扫描 {total} 处端点（{len(topics)} 话题 / {len(services)} 服务）")
    if problems:
        print(f"发现问题 {len(problems)} 条：")
        for item in problems:
            print(f"  [FAIL] {item}")
        return 1
    print("契约一致：类型与收发配对全部对得上。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
