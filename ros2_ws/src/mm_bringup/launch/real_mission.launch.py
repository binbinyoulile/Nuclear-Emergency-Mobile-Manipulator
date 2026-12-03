"""一键拉起真机：底盘 + 机械臂 + 感知 + 任务节点。

用法::

    ros2 launch mm_bringup real_mission.launch.py ur_host:=192.168.127.6
    ros2 launch mm_bringup real_mission.launch.py ur_host:=192.168.127.6 can_interface:=can0
    # 只起驱动、不跑任务（先单独点动确认方向）：
    ros2 launch mm_bringup real_mission.launch.py mission:=false

和 ``sim_mission.launch.py`` 的区别
-----------------------------------
1. **没有仿真桥**：``/clock``、``/sim/*``、``SolveIK``、相机都由真机节点提供，所以
   任务节点用 ``clock_source:=wall``（按 20 ms 墙钟定节拍）；
2. **夹爪与底盘的话题/类型与仿真完全一致**（``/car1/gripper/command`` 是
   ``mm_msgs/GripperCommand``，``/car1/wheel_command`` 是 ``mm_msgs/WheelCommand``），
   由 ``scripts/check_ros_contract.py`` 静态校验；
3. 相机走 ``realsense2_camera``，话题名与仿真桥约定的一致。

**这份 launch 从未在真机上跑过**（截至 2026-12-03 没有控制柜可用）。它存在的意义是
把"真机需要哪些节点、参数怎么填"写成可执行的清单，而不是靠人记。首跑前请按
``docs/real_machine_first_run.md`` 的分段上电流程，**不要直接跑本文件**。

还缺的东西（见 ``docs/real_machine_gap.md``）
--------------------------------------------
- ``map → car1/arm_base_link`` 的 TF 没有发布者：底盘只发里程计、没有 ``robot_state_publisher``
  的 URDF。缺它 ``SolveIK`` 就无法把世界坐标换到臂座系，任务在第一次抬臂时失败。
- ``/sim/target_truth``、``/sim/object_pose``、``/sim/contacts`` 是仿真专用，
  真机上 ``wait_ready()`` 会因缺 ``/sim/object_pose`` 超时。
  所以本 launch 默认 ``mission:=false``，只起驱动。

重要性等级：A（真机启动入口）。
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _repo_root() -> str:
    """从本文件真实路径反推仓库根（--symlink-install 时 realpath 指回源码树）。"""
    here = Path(os.path.realpath(__file__)).resolve()
    return str(here.parents[4])


def generate_launch_description() -> LaunchDescription:
    repo_root = _repo_root()
    ur_host = LaunchConfiguration("ur_host")
    can_interface = LaunchConfiguration("can_interface")
    backend = LaunchConfiguration("backend")
    mission = LaunchConfiguration("mission")
    camera = LaunchConfiguration("camera")
    max_speed = LaunchConfiguration("max_speed")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "ur_host",
                default_value="192.168.127.6",
                description="UR 控制柜静态 IP（旧代码里出现过 192.168.127.6 / .100 / .80）",
            ),
            DeclareLaunchArgument(
                "can_interface", default_value="can0", description="SocketCAN 接口名"
            ),
            DeclareLaunchArgument(
                "backend",
                default_value="socket",
                description="机械臂后端：socket（真机）/ loopback（不接臂的空跑）",
            ),
            DeclareLaunchArgument(
                "mission",
                default_value="false",
                description="是否同时起任务节点；默认否，先单独验驱动",
            ),
            DeclareLaunchArgument(
                "camera", default_value="true", description="是否起 realsense2_camera"
            ),
            DeclareLaunchArgument(
                "max_speed",
                default_value="0.3",
                description="底盘限速 m/s；首跑必须远低于空载上限 1.0",
            ),
            Node(
                package="mm_base",
                executable="base_node",
                name="mm_base_node",
                output="screen",
                parameters=[
                    {
                        "car": "car1",
                        "backend": "socketcan",
                        "can_interface": ParameterValue(can_interface, value_type=str),
                        "max_speed": ParameterValue(max_speed, value_type=float),
                        # 真机别开 /cmd_vel 遥控入口：任务运行时两个源会互相顶
                        "enable_twist": False,
                    }
                ],
            ),
            Node(
                package="mm_arm",
                executable="arm_node",
                name="mm_arm",
                output="screen",
                parameters=[
                    {
                        "backend": ParameterValue(backend, value_type=str),
                        "ur_host": ParameterValue(ur_host, value_type=str),
                    }
                ],
            ),
            Node(
                package="mm_perception",
                executable="target_localizer",
                name="mm_target_localizer",
                output="screen",
                additional_env={"MM_REPO_ROOT": repo_root},
                parameters=[{"use_sim_time": False}],
            ),
            Node(
                package="mm_perception",
                executable="lidar_summary",
                name="mm_lidar_summary",
                output="screen",
                additional_env={"MM_REPO_ROOT": repo_root},
                parameters=[
                    {
                        "use_sim_time": False,
                        "mode": "publish",
                        "car": "car1",
                        # 真车是单线 2D 思岚 A2：必须走 scan 且关掉地面门限
                        # （扫描点全在 z=0，地面门限会把所有点当贴地丢掉、输出全 inf）
                        "input": "scan",
                        "filter_ground": False,
                    }
                ],
            ),
            Node(
                package="realsense2_camera",
                executable="realsense2_camera_node",
                name="camera",
                output="screen",
                condition=IfCondition(camera),
                parameters=[{"align_depth": True}],
                remappings=[
                    ("/camera/color/image_raw", "/car1/camera/color/image_raw"),
                    (
                        "/camera/aligned_depth_to_color/image_raw",
                        "/car1/camera/aligned_depth_to_color/image_raw",
                    ),
                    ("/camera/color/camera_info", "/car1/camera/color/camera_info"),
                ],
            ),
            Node(
                package="mm_mission",
                executable="mission_node",
                name="mm_mission",
                output="screen",
                condition=IfCondition(mission),
                additional_env={"MM_REPO_ROOT": repo_root},
                parameters=[
                    {
                        "use_sim_time": False,
                        # 真机没有仿真桥：用墙钟定节拍，等 /clock 会一直等下去
                        "clock_source": "wall",
                        "mode": "mission",
                    }
                ],
            ),
        ]
    )
