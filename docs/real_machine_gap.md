# 真机侧还缺什么（2026-12-03 晚更新）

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
| `mm_arm` ROS 侧构建与启动 | VM `colcon build` + `ros2 run mm_arm arm_node -p backend:=loopback` | 7 包构建通过；节点起来后话题 `/car1/arm/{joint_command,joint_states}`、`/car1/gripper/{command,state}`，服务 `/car1/arm/{stop,reset,solve_ik}` 齐全 |
| 夹爪契约 | VM 上 publish `GripperCommand(position=0.02)` | 收到 `GripperState.position=0.02`、`moving=True`；节点日志「夹爪：宽度 40.0 mm，力度 25.0 N」 |
| 急停锁存 | VM 上先 call `/car1/arm/stop` 再连发 20 帧目标 | 日志「已锁存急停…后续关节目标全部丢弃」；`reset` 后「锁存已解除」 |
| 契约一致性 | `python scripts/check_ros_contract.py` | 98 处端点全对得上 |
| `mm_base` 协议层 | `ros2 run mm_base selftest` | 112/112 PASS |
| **TF 用的 URDF 与逆解同源** | `python scripts/check_tf_model.py` | 200 组位置 0.0000 mm、姿态 0.0000° |
| **TF 树与 SolveIK** | VM 上 `real_mission.launch.py backend:=loopback base_enabled:=false` + 临时 `map→car1/base_link` | `tf2_echo map car1/pinch` 持续输出、帧名带 `car1/` 前缀；`solve_ik` 目标 (0,0,1.0) 的 `position_error=8.4e-05 m` |

## 二、已经补上、但数值要真机校的两件（2026-12-03 晚）

### 1. TF 链（代码就绪，VM 上验过）

**补了什么**：`mm_bringup/urdf/ur10_rg2_tf.urdf`（只描述关节链与 RG2 工具，无网格）
+ `robot_state_publisher`（`frame_prefix:=car1/`）+ 两条静态变换
（`car1/base_link → car1/arm_base_link` 用实车布置 `(0.216, 0, 0.45956)` 与
`Rz(180°)`；`car1/wrist_3_link → car1/camera_link` 用手眼估算值）；底盘节点新增
`map → car1/base_link`（里程计位姿）的 TF 广播。

**还差什么**：
- 臂座偏移与 180° 朝向是**实车布置值**，不是真机实测值，装好后要复测；
- URDF 的连杆链取自仿真模型。首跑用示教器读 `pinch` 的世界位置核对——差 >1 cm
  说明 UR10 的肩部偏置方向（+y / −y）与模型相反，改 URDF 的 y 符号并重跑
  `check_tf_model.py`；
- 相机那条静态变换的默认值是**仿真估算值**：拿到同一套安装的标定结果后按
  `camera_x / camera_y / camera_z / camera_pitch` 四个 launch 参数传进去（不用改代码）。
  `slam20220903/vision_rocr6/config/eyeToHand_calibration.yaml` 有当年的 R/t，
  但那是 ROCR6 的安装，只能当量级参考）。

### 2. `/sim/object_pose` 依赖（已解耦，仿真行为不变）

**改了什么**：`mission_node` 新增参数 `require_object_pose`（默认 true）。真机 launch
传 false：`wait_ready()` 不再等 `/sim/object_pose`；`target_truth` 缺失时
`vision_error_mm` 记 null（不判失败），`DualCarMission` 接受 `target_truth=None`；
`/sim/contacts` 缺失时默认 0。

**仿真为什么没变**：参数默认 true，旧路径一字未改。A 轨 21 种子与冻结基线
`compare_metrics --tol 1e-9` 逐位一致（`reports/round2_a.csv`），B 轨 21/21
（`reports/round2_b.csv`）。

## 三、还要真机才能做的两件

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
- `moving` 由「最近一次 RG2 下发到收到稳定宽度之间」决定，而不是现在的固定窗口。

**补完怎么验**：手压两指，`ros2 topic echo /car1/gripper/state` 的 `position`
应随之变化；松开后 `moving` 回到 false。

### 4. 真机 `realsense2_camera` 的话题与内参（**内参不用重标**）

**现状**：`mm_perception/target_localizer.py` 订阅
`/car1/camera/{color/image_raw, aligned_depth_to_color/image_raw, color/camera_info}`，
与 `sim_bridge` 的话题名一致；内参不是手填的，是从 `camera_info` 里读
`k[0]=fx, k[4]=fy, k[2]=cx, k[5]=cy`（第 128-129 行）。`real_mission.launch.py` 已经把
`realsense2_camera` 的默认话题 remap 到这组名字，参数照厂家 ROS1 配置取
（1920×1080 color @6 fps、1280×720 depth @6 fps、`align_depth:=true`）。

**为什么不用重标**：`camera_info` 就是 D435i 自己的出厂标定值，同一台相机、同一分辨率
不会变。厂家 2022 年那份 `intrinsic_calibration.yaml`（fx 1361.18 / fy 1364.44 /
cx 973.83 / cy 535.61，1920×1080）与我们要用的分辨率一致，可直接当"应该看到什么"的对照。

**第一次连通后核对一条命令**：

```bash
ros2 topic echo /car1/camera/color/camera_info --once   # 看 k: 前六个值
```

期望 fx/fy 在 1355~1370、cx≈974、cy≈536（±1%）。**只有偏差 >1%、换相机或换分辨率才重标**；
另外用桌上一根已知长度的杆量一次深度（`target_localizer` 输出的距离与卷尺比），
<5 mm 就算可用。仿真里的 0.845~3.880 mm 是仿真内参下的结果，真机误差要单独量，
但只要内参对、外参对，量级不会差一个数量级。

**外参**（`car1/wrist_3_link → car1/camera_link`）：只要相机支架、转接板与安装孔位
没变，这组 6 个数**与臂型号无关**——眼在手上的外参本质是"法兰→相机"的刚性连接。
2026-12-03 用户确认：真机与当年（同一台车、同一个臂座、同一个相机支架）是**同一套安装**，
所以这组外参可以直接沿用，不需要重标。仓库默认的 `(0, 0.12, 0.20, 下俯 28.5°)` 就是按
这套安装给的，拿到当年的数后按 `camera_x / camera_y / camera_z / camera_pitch` 四个
launch 参数传进去，不用改代码。

现场只需一次 5 分钟核对（不是标定）：把杆放在卷尺量得出的位置，让
`target_localizer` 输出世界坐标，与卷尺比——**差 <1 cm 就直接用**；差得多就把差值补到
`camera_x/y/z` 上，一次就能收敛。姿态不对（目标在画面中心但 pinch 对不准）才需要
按 `docs/real_machine_calibration.md` 的 10~15 个位姿流程补标。

## 四、已经修掉的真机缺陷（留档，避免重新引入）

| 缺陷 | 后果 | 修法 |
|---|---|---|
| 夹爪话题 `Float64MultiArray` vs `GripperCommand`、mm 对 m | 真机夹爪永不动作，而任务层照常计时抬臂 | mm_arm 改订阅 `/car1/gripper/command`，半开度 m × 2000 → RG2 全宽 mm |
| `GRIPPER_WIDTH_MAX_MM = 100` 而张爪是 110 mm | 每次张爪都抛 `ProtocolError` | 上限改 110 |
| mm_arm 不发布 `GripperState` | `force()` 恒为 0，夹持是否成功在真机上完全不可观测 | 新增发布（指令回显，见三.3） |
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
| 真机没有 `map→arm_base_link` 的 TF | `SolveIK` 查不到臂座位姿，抬臂必失败 | URDF + `robot_state_publisher` + 底盘 TF 广播；`check_tf_model.py` 对拍 |
| 真机没有 `/sim/object_pose` | `wait_ready()` 60 s 超时，mission 起不来 | `require_object_pose:=false`；视觉误差记 null |
| `sim_bridge` 把夹爪 `ctrl` 当实测发布 | 仿真里"夹爪状态永远完美"，掩盖真机缺反馈 | `position` 改读 `rg2_jaw_pos_joint` 的 qpos，`moving` 用同一实测值 |

## 五、本轮**没有**动的东西（说明清楚，不假装做过）

- **RG2 力反馈**：见三.3。要真机才能调，现在写代码就是猜。
- **四轮差速改造**：`WHEEL_TRACK = 0.555`（任务层）与 `WHEEL_TRACK_CMD_M = 0.61`
  （底盘指令）仍是两份。任务层用前者把横摆拆成左右轮速，后者只在 `enable_twist`
  的遥控路径里用——**两条路径不叠加**，所以现在不会互相污染；但等真车跑通、
  量出实际轮距后应该合并成一份。改造要动 XML 与两个 follower，排在路跑之后。
- **`ROS_LOCALHOST_ONLY` / DDS 配置**：真机上车时按实际网络定，现在写死没意义。
- **相机内参重标定**：见三.4，要相机在手才能做。
