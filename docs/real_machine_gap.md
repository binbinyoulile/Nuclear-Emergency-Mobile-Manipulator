# 真机侧还缺什么（2026-12-03）

这份文档存在的理由：`README` 里那句"只换 launch"曾经是错的——任务层与真机驱动之间
**缺了一整层**，而两边各自都能跑，所以任何单文件检查都发现不了。下面每一项都写清
"缺了会怎样、怎么补、补完怎么验"，不写"以后再做"。

判定口径：**"已验"= 有跑过的输出可查**；"未验"一律标出来，不靠推测。

---

## 一、已经通了（有输出可查）

| 项 | 验证方式 | 结果 |
|---|---|---|
| `mm_arm` 协议层 | `python -m mm_arm.selftest` | 26/26 PASS（Windows 与 Ubuntu 都跑过） |
| `mm_arm` 逆解与模型一致 | `python scripts/check_arm_kinematics.py` | 正解 200 组位置偏差 0.0000 mm、姿态 0.0000°；往返 50 组残差 0.000 mm |
| `mm_arm` ROS 侧构建与启动 | VM `colcon build` + `ros2 run mm_arm arm_node -p backend:=loopback` | 7 包 7.4 s 构建通过；节点起来后话题 `/car1/arm/{joint_command,joint_states}`、`/car1/gripper/{command,state}`，服务 `/car1/arm/{stop,reset,solve_ik}` 齐全 |
| 夹爪契约 | VM 上 publish `GripperCommand(position=0.02)` | 收到 `GripperState.position=0.02`、`moving=True`；节点日志「夹爪：宽度 40.0 mm，力度 25.0 N」 |
| 急停锁存 | VM 上先 call `/car1/arm/stop` 再连发 20 帧目标 | 日志「已锁存急停…后续关节目标全部丢弃」；`reset` 后「锁存已解除」 |
| 契约一致性 | `python scripts/check_ros_contract.py` | 98 处端点全对得上 |
| `mm_base` 协议层 | `ros2 run mm_base selftest` | 112/112 PASS |

## 二、还缺的四层（按"补不补得动"排序）

### 1. `map → car1/arm_base_link` 的 TF（**阻塞**，没有它抬臂必失败）

**缺了会怎样**：`mm_arm` 的 `SolveIK` 服务要把任务层给的世界坐标换到臂座系，靠的就是
这条 TF。没有它服务返回 `position_error=1e9`，`RosArm.start_world` 直接抛
`RuntimeError("IK 残差过大")` → 任务在第一次抬臂时失败。

**怎么补**：起 `robot_state_publisher` 加载一个 UR10 + RG2 的 URDF，再补底盘到臂座的
静态变换。URDF 不必自己写：`universal_robots_ur10e` 的 Menagerie 包里有 URDF/mesh，
按 `models/universal_robots_ur10e/` 的同一套几何参数改。

**补完怎么验**：`ros2 run tf2_ros tf2_echo map car1/arm_base_link` 能持续输出；
`ros2 service call /car1/arm/solve_ik mm_msgs/srv/SolveIK "{target: {x: ..., y: ..., z: ...}}"` 的
`position_error` 应 < 0.02 m。

### 2. `/sim/object_pose` 等仿真专用话题（**阻塞** `mission` 模式）

**缺了会怎样**：`MissionNode.wait_ready()` 要求 `_object is not None`，而它只由
`/sim/object_pose` 填充。真机没有这个发布者 → 60 s 后 `TimeoutError` → 任务节点退出。
`/sim/target_truth`（视觉误差验收）与 `/sim/contacts` 同理。

**怎么补**：三选一，按代价从低到高：

1. **最小改法**：给 `wait_ready()` 加参数 `require_sim_topics`（默认 true 保持仿真行为），
   真机 launch 传 false；同时 `target_truth()` 返回 None 时把视觉误差记为 `null` 而不是
   让任务失败。改完重跑两轨 21 种子（仿真行为必须逐位不变）。
2. 真机侧另起一个「作业对象跟踪」节点，用视觉给 `/sim/object_pose` 供数（粗即可，
   它只用于投放后验收）。
3. 直接从任务层去掉对 object_pose 的依赖，改用夹爪 `GripperState.moving`。

**为什么现在没做**：方案 1 动了 `mission_core`/`node.py` 的验收路径，必须重跑两轨
21 种子确认逐位不变（`compare_metrics --tol 1e-9`）。这是一次独立改动，不该和本轮
契约修复混在一起提交。

### 3. RG2 的实测宽度/夹持力回传（**影响夹取成功率判断**）

**缺了会怎样**：`/car1/gripper/state` 的 `position`/`effort` 是**上次下发的指令值**，
不是实测。任务层 `mission_core.py` 里那句 `finger force after close` 在真机上打印的是
目标力，不是实际夹住没有。

**怎么补**：RG2 URCap 的安装节点代码会开一条 socket 回传 `measure_width`
（legacy 的 `RG2Test.script` 里是 `socket_open("192.168.0.200", 8888)` +
`socket_send_string(measure_width, ...)`）。`mm_arm` 需要：

- 起一个 TCP server（端口可配），收 UR 发来的宽度字符串；
- 把它换成半开度填进 `GripperState.position`，`effort` 用 RG2 的 `grip_detected`
  数字输入反推；
- `moving` 由「最近一次 RG2 下发到收到稳定宽度之间」决定，而不是现在的固定 1 s 窗口。

**补完怎么验**：手压两指，`ros2 topic echo /car1/gripper/state` 的 `position`
应随之变化；松开后 `moving` 回到 false。

### 4. 真机 `realsense2_camera` 的话题名与内参（**可能只需改前缀**）

**现状**：`mm_perception/target_localizer.py` 订阅
`/car1/camera/{color/image_raw, aligned_depth_to_color/image_raw, color/camera_info}`，
与 `sim_bridge` 的话题名一致。`real_mission.launch.py` 已经把 `realsense2_camera` 的
默认话题 remap 到这组名字。

**还没验的**：`align_depth:=true` 的实际话题名在 Humble 版 realsense-ros 里是
`/camera/aligned_depth_to_color/image_raw`（应该对），以及**内参必须重新标定**——
`camera_info` 会用相机自己报的 fx/fy/cx/cy，与仿真的渲染内参差多少还不知道。
仿真里视觉误差 0.72~4.73 mm 是在仿真内参下测的，真机上的误差要单独量。

## 三、已经修掉的真机缺陷（留档，避免重新引入）

| 缺陷 | 后果 | 修法 |
|---|---|---|
| 夹爪话题 `Float64MultiArray` vs `GripperCommand`、mm 对 m | 真机夹爪永不动作，而任务层照常计时抬臂 | mm_arm 改订阅 `/car1/gripper/command`，半开度 m × 2000 → RG2 全宽 mm |
| `GRIPPER_WIDTH_MAX_MM = 100` 而张爪是 110 mm | 每次张爪都抛 `ProtocolError` | 上限改 110 |
| mm_arm 不发布 `GripperState` | `force()` 恒为 0，夹持是否成功在真机上完全不可观测 | 新增发布（指令回显，见二.3） |
| 底盘 `/cmd_vel`（Twist）vs 任务层 `WheelCommand`（rad/s） | 真机底盘一条指令都收不到 | mm_base 改订阅 `/{car}/wheel_command`，rad/s × 0.1525 → m/s |
| 底盘发无前缀 `/odom`、`/joint_states` | 任务层听 `/car1/...`，双向都断 | 加 `car` 参数，话题加前缀 |
| 底盘 `frame_id="odom"` | 任务层当世界系用，与仿真的 `map` 不一致 | 改 `map` |
| 后轮关节名顺序两轨互换 | 按 `velocity[:4]` 取值的下游静默把后轮接反 | mm_base 按 `[fl, fr, rl, rr]` 重排；`adapters.wheel_speeds()` 改按名字查表 |
| 20 ms 定时器里 `sendall` 可阻塞 3 s | 同执行器的 `/car1/arm/stop` 一起卡死 | 脚本 socket 设 50 ms 超时，超时抛 `UrError` 并清目标 |
| `/car1/arm/stop` 不锁存 | 软急停有效期不到一个控制帧 | 加 `_stopped` 锁存 + `/car1/arm/reset` |
| 无绝对关节限位 | 越界目标会被一帧帧挪过去 | `kinematics.within_limits` + `servoj`/`joint_command` 两处校验 |
| `movej_script` 静默钳位到 ±2π | 臂安静地走到不是你指的位置 | 越界抛 `ProtocolError` |
| 夹爪动作期间停发 `servoj` 1 s | UR watchdog 停臂，恢复时"停住再猛一窜" | 保留目标、窗口结束后继续 |
| `servoj` 的 `t` 用配置周期 | 时序误差累积成跟踪滞后 | 用实测周期，超 50 ms 跳过该帧 |
| 底盘反馈断流时里程计静默冻结 | 车继续跑，任务层用冻住的位姿做路径跟随 | 加 `feedback_timeout` 与故障锁存 |
| 任务层 `joint_positions()` 无状态返回全零 | 在捏造的姿态上选抓取自旋角 | 改抛 `RuntimeError` |
| 任务层等 `/clock`，真机没有 | 60 s 超时退出 | `clock_source:=wall` |

## 四、本轮**没有**动的东西（说明清楚，不假装做过）

- **`/sim/object_pose` 依赖**：见二.2。动了必须重跑两轨 21 种子，单独一次改动。
- **RG2 力反馈**：见二.3。要真机才能调，现在写代码就是猜。
- **四轮差速改造**：`WHEEL_TRACK = 0.555`（任务层）与 `WHEEL_TRACK_CMD_M = 0.61`
  （底盘指令）仍是两份。任务层用前者把横摆拆成左右轮速，后者只在 `enable_twist`
  的遥控路径里用——**两条路径不叠加**，所以现在不会互相污染；但等真车跑通、
  量出实际轮距后应该合并成一份。改造要动 XML 与两个 follower，排在路跑之后。
- **`sim_bridge` 的夹爪状态回显**：它把 `ctrl` 当实测发布（`P1` 级），改了要重跑
  21 种子，且它正是掩盖"真机没有 GripperState"的原因。改 `mm_arm` 之后这条已经
  不再是盲区（真机侧有了），仿真侧保留现状更安全。
- **`ROS_LOCALHOST_ONLY` / DDS 配置**：真机上车时按实际网络定，现在写死没意义。
