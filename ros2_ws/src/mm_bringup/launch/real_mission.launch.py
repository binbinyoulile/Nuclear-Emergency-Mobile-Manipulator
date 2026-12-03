"""一键拉起真机：底盘 + 机械臂 + 感知 + TF + 任务节点。

用法::

    ros2 launch mm_bringup real_mission.launch.py ur_host:=192.168.127.6
    ros2 launch mm_bringup real_mission.launch.py ur_host:=192.168.127.6 can_interface:=can0
    # 只起驱动、不跑任务（先单独点动确认方向）：
    ros2 launch mm_bringup real_mission.launch.py mission:=false
    # 没有控制柜时验证 TF 与逆解链（臂走回环，底盘不起）：
    ros2 launch mm_bringup real_mission.launch.py backend:=loopback mission:=false can_interface:=

和 ``sim_mission.launch.py`` 的区别
-----------------------------------
1. **没有仿真桥**：``/clock``、``SolveIK``、相机都由真机节点提供，任务节点用
   ``clock_source:=wall``（按 20 ms 墙钟定节拍）；
2. **夹爪与底盘的话题/类型与仿真完全一致**（``/car1/gripper/command`` 是
   ``mm_msgs/GripperCommand``，``/car1/wheel_command`` 是 ``mm_msgs/WheelCommand``），
   由 ``scripts/check_ros_contract.py`` 静态校验；
3. **TF 链自己发**：底盘发 ``map → car1/base_link``（里程计），本文件发
   ``car1/base_link → car1/arm_base_link``（实车布置偏移）与
   ``car1/wrist_3_link → car1/camera_link``（手眼估算值）；
   ``robot_state_publisher`` 用 ``ur10_rg2_tf.urdf`` 把关节角变成
   ``car1/arm_base_link → … → car1/pinch``。URDF 与 ``mm_arm.kinematics`` 由
   ``scripts/check_tf_model.py`` 逐点对拍（0.1 mm / 0.01°）；
4. 相机走 ``realsense2_camera``，话题名与仿真桥约定的一致；
5. 真机没有 ``/sim/object_pose``、``/sim/target_truth``：任务节点传
   ``require_object_pose:=false``，视觉误差记 null。流水线本身不受影响。

**这份 launch 从未在真机上跑过**（截至 2026-12-03 没有控制柜可用）。它存在的意义是
把"真机需要哪些节点、参数怎么填"写成可执行的清单，而不是靠人记。首跑前请按
``docs/real_machine_first_run.md`` 的分段上电流程，**不要直接跑本文件**。

还缺的东西（见 ``docs/real_machine_gap.md``）
--------------------------------------------
- 手眼（``wrist_3 → camera_link``）现在是**仿真估算值**，真机必须标定后替换；
- 臂座偏移 ``(0.216, 0, 0.45956)`` 与 ``Rz(180°)`` 来自实车布置，真机装好后要复测；
- ``/car1/arm_base_link`` 的 URDF 连杆取自仿真模型，首跑要用示教器核对 pinch 的
  世界位置（差 >1 cm 说明镜像方向不对，见 ``docs/real_machine_gap.md``）。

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

#: 实车布置：臂座在车体坐标系里的位置与朝向（MJCF 里 base body 的 pos/quat 同源）。
ARM_BASE_XYZ = ("0.216", "0", "0.45956")
ARM_BASE_YAW = "3.141592653589793"

#: 手眼估算值：相机光心相对法兰（仿真 model 里的 camera 标签）。**真机必须标定替换**。
CAMERA_XYZ = ("0", "0.12", "0.20")
CAMERA_PITCH = "-0.4974188368183839"  # 下俯 28.5°


def _source_file() -> Path:
    """本文件的真实路径（--symlink-install 时 realpath 指回源码树）。"""
    return Path(os.path.realpath(__file__)).resolve()


def _repo_root() -> str:
    """从 launch 文件反推仓库根：<repo>/ros2_ws/src/mm_bringup/launch/本文件。"""
    return str(_source_file().parents[4])


def _urdf_text() -> str:
    """读取 TF 用的 URDF（与源码树同一份，不依赖安装在 share 里的副本）。"""
    return (
        _source_file().parent.parent / "urdf" / "ur10_rg2_tf.urdf"
    ).read_text(encoding="utf-8")


def generate_launch_description() -> LaunchDescription:
    repo_root = _repo_root()
    ur_host = LaunchConfiguration("ur_host")
    can_interface = LaunchConfiguration("can_interface")
    backend = LaunchConfiguration("backend")
    mission = LaunchConfiguration("mission")
    camera = LaunchConfiguration("camera")
    max_speed = LaunchConfiguration("max_speed")
    base_enabled = LaunchConfiguration("base_enabled")
    # 臂座与相机的安装量做成参数：真机装好后用卷尺/手眼标定复测，改 launch 参数即可，
    # 不用改代码（这两个量是"装配尺寸"，不是算法常量）。
    arm_base_x = LaunchConfiguration("arm_base_x")
    arm_base_y = LaunchConfiguration("arm_base_y")
    arm_base_z = LaunchConfiguration("arm_base_z")
    arm_base_yaw = LaunchConfiguration("arm_base_yaw")
    camera_x = LaunchConfiguration("camera_x")
    camera_y = LaunchConfiguration("camera_y")
    camera_z = LaunchConfiguration("camera_z")
    camera_pitch = LaunchConfiguration("camera_pitch")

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
            DeclareLaunchArgument(
                "base_enabled",
                default_value="true",
                description="是否起底盘节点；没有 CAN 时置 false 只验臂与 TF",
            ),
            DeclareLaunchArgument(
                "arm_base_x", default_value=ARM_BASE_XYZ[0],
                description="臂座相对车体的 x，m（实车布置估算；真机装好后复测）",
            ),
            DeclareLaunchArgument(
                "arm_base_y", default_value=ARM_BASE_XYZ[1], description="臂座 y，m"
            ),
            DeclareLaunchArgument(
                "arm_base_z", default_value=ARM_BASE_XYZ[2], description="臂座 z，m"
            ),
            DeclareLaunchArgument(
                "arm_base_yaw", default_value=ARM_BASE_YAW,
                description="臂座绕 z 的朝向，rad（180° = 臂朝车尾安装）",
            ),
            DeclareLaunchArgument(
                "camera_x", default_value=CAMERA_XYZ[0],
                description="相机光心相对法兰的 x，m（手眼标定/沿用结果）",
            ),
            DeclareLaunchArgument(
                "camera_y", default_value=CAMERA_XYZ[1], description="相机 y，m"
            ),
            DeclareLaunchArgument(
                "camera_z", default_value=CAMERA_XYZ[2], description="相机 z，m"
            ),
            DeclareLaunchArgument(
                "camera_pitch", default_value=CAMERA_PITCH,
                description="相机下俯角，rad（负值朝下）",
            ),
            Node(
                package="mm_base",
                executable="base_node",
                name="mm_base_node",
                output="screen",
                condition=IfCondition(base_enabled),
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
            # 关节角 → TF。frame_prefix 把 URDF 的 link 名整体加上 car1/，
            # 与任务层查的 car1/arm_base_link、car1/pinch 对齐。
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="car1_robot_state_publisher",
                output="screen",
                parameters=[
                    {"robot_description": _urdf_text(), "frame_prefix": "car1/"}
                ],
                remappings=[("/joint_states", "/car1/arm/joint_states")],
            ),
            # 车体 → 臂座：实车布置偏移 + 绕 z 180°（臂朝车尾安装）。
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="car1_arm_base_tf",
                arguments=[
                    "--x", arm_base_x,
                    "--y", arm_base_y,
                    "--z", arm_base_z,
                    "--yaw", arm_base_yaw,
                    "--frame-id", "car1/base_link",
                    "--child-frame-id", "car1/arm_base_link",
                ],
                output="screen",
            ),
            # 腕部 → 相机：手眼估算值，真机标定后替换这里的六个数字。
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="car1_camera_tf",
                arguments=[
                    "--x", camera_x,
                    "--y", camera_y,
                    "--z", camera_z,
                    "--pitch", camera_pitch,
                    "--frame-id", "car1/wrist_3_link",
                    "--child-frame-id", "car1/camera_link",
                ],
                output="screen",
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
                parameters=[
                    {
                        "align_depth": True,
                        # 厂家 ROS1 配置是 1920x1080 color @6 fps、1280x720 depth @6 fps；
                        # 6 fps 在真机上是实测能跑的值，先照抄，视觉节拍够用（单次成像）。
                        "color_width": 1920,
                        "color_height": 1080,
                        "color_fps": 6,
                        "depth_width": 1280,
                        "depth_height": 720,
                        "depth_fps": 6,
                    }
                ],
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
                        # 真机没有 /sim/object_pose 与 /sim/target_truth
                        "require_object_pose": False,
                        "mode": "mission",
                    }
                ],
            ),
        ]
    )
