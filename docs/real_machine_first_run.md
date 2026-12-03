# 真机首跑操作卡（一页，照着做）

> 这份只写「人要做什么、看到什么算对、出问题看哪」。协议与排查细节在
> `docs/can_driver.md`，各项公差在 `docs/real_machine_calibration.md`。
> 一条命令的自动化版本是 `scripts/bench_real.py`。

## 0. 车还没到（现在就能做）

```bash
# 在 Ubuntu 虚拟机上跑一次，确认脚本本身没问题（不需要车、不需要 CAN）
python3 scripts/bench_real.py --backend loopback
```

应该看到 `4 PASS / 0 FAIL / 4 SKIP`，SKIP 的是"CAN 接口"与两个传感器话题——正常。

**这一步要一次性打通的三件事**（需要 sudo 密码，跑一次就好）：

```bash
echo "qq ALL=(ALL) NOPASSWD: /usr/bin/python3, /usr/sbin/ip, /usr/bin/apt-get, /usr/sbin/modprobe" \
  | sudo tee /etc/sudoers.d/dsh-can >/dev/null \
  && sudo chmod 440 /etc/sudoers.d/dsh-can \
  && sudo apt-get install -y can-utils \
  && sudo ip link show >/dev/null && echo PREP_OK
```

看到 `PREP_OK` 就说明：免密 sudo 配好了、`candump`/`cansend` 装好了、`ip` 能用。
**这一步做完之后，跑自检、看反馈帧都可以远程代做，不用你每次输密码。**

### 0.1 现在就能验的 TF 链与逆解（无控制柜）

这是 2026-12-03 补上的那条"缺了一整层"的链，**先在虚拟机上验一遍**，比到现场再查快得多：

```bash
source ~/mm_repo/install/setup.bash
# 臂走回环，底盘与相机都不起（没有 CAN、没有 D435i）
ros2 launch mm_bringup real_mission.launch.py \
  backend:=loopback base_enabled:=false mission:=false camera:=false

# 另开一个终端（底盘节点没起，先临时补一条 map→车体，真机上不要加这条）
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id car1/base_link

ros2 run tf2_ros tf2_echo map car1/pinch
# 应持续输出 Translation/Rotation，帧名都带 car1/ 前缀

ros2 service call /car1/arm/solve_ik mm_msgs/srv/SolveIK \
  "{target: {x: 0.0, y: 0.0, z: 1.0}, orientation: {w: 0.0, x: 1.0, y: 0.0, z: 0.0}}"
# 期望 joint_positions 有 6 个值、position_error 远小于 0.001（实测 8.4e-05）
```

两条都不对时先看 `ros2 topic echo /tf` 有没有 `car1/` 开头的帧：没有说明
`robot_state_publisher` 没起来或 `/joint_states` 没接上（launch 里 remap 到
`/car1/arm/joint_states`）。

**真机上还要多做一步**：用示教器把 `pinch` 的实际世界坐标读出来，和
`tf2_echo map car1/pinch` 比——差 >1 cm 说明臂座偏移或镜像方向不对，见
`docs/real_machine_gap.md` 二.1。

## 1. 到场前，先确认四件事

| 项 | 怎么确认 | 不对会怎样 |
|---|---|---|
| 四个轮子**全部架空** | 垫砖或吊起，手推轮子能自由转 | 没架空给速度会直接窜出去 |
| 两条**急停**在手边 | 按一下确认能断电，再复位 | 唯一能立刻停住车的东西 |
| 电池 **> 45 V** | 看面板或万用表 | 低于 45 V 厂家禁止行驶 |
| **两人在场**、平地 | 一人操作一人盯车 | 电机无制动器，坡道会溜车 |

## 2. 接线

1. USB-CAN 适配器插到**跑虚拟机的那台电脑**的 USB 口；
2. VMware 菜单 →「虚拟机」→「可移除设备」→ 找到适配器 →「连接」；
3. CAN 线两端各 120 Ω 终端电阻（厂家文档没逐条写，这是 CAN 常规要求）；
4. 在虚拟机里确认设备出现：

```bash
ip -br link | grep can        # 应该出现 can0
```

**看到 `can0` 就说明虚拟机拿到了设备**；没有就是 USB 直通那一步没做对。

## 3. 拉起 CAN 总线

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 up type can bitrate 1000000
ip -details link show can0 | head -3
```

应该看到 `state UP` 和 `bitrate 1000000`。

## 4. 跑自检（这一步之后可以交给我远程做）

```bash
cd ~/mm_repo
sudo python3 scripts/bench_real.py --backend socketcan --can can0
```

第一次跑要**手动输入一次 `yes`**（脚本会问：轮子架空了吗、周围没人吗、急停在手吗）。
这个确认必须由现场的人按——确认完就可以把控制权交给远程。

八项结果的含义：

| 项 | PASS 意味着 | FAIL 先查什么 |
|---|---|---|
| 1 CAN 接口 | 接口 UP、1000 kbps | `ip link`；适配器是否直通进 VM |
| 2 启动握手 | 四个驱动器都应答了使能与转速模式 | CAN 接线、驱动器供电、ID 是否 `0x101~0x104` |
| 3 反馈频率 | 每轮 ≥ 20 Hz | 掉太多说明 CPU 忙，不影响安全 |
| 4 四轮方向 | 四个编码器同向且都在转 | 反向 → 电机相序；不动 → 机械卡死/编码器 |
| 5 起转门限 | （记录项，看几路起转） | 某路总不起转 → 该轮机械阻力过大 |
| 6 里程计 | 直行距离吻合 ≤ 0.5% | 偏差大 → 第 5 步做轮径校准 |
| 7 雷达 `/scan` | 话题在发数据 | 驱动没启动时 SKIP 属正常 |
| 8 机械臂 `/joint_states` | 同上 | UR 驱动没接时 SKIP 属正常 |

结果同时写进 `reports/bench_real_<时间>.csv`，**留着**，下次改完东西再跑一遍对比。

## 5. 如果里程计那项 FAIL（约 15 分钟）

1. 轮子**落地**，找一条 2 米以上的直线；
2. 慢速直行一段，用卷尺量车实际走过的距离（比如 1.982 m）；
3. 带上量到的数重跑：

```bash
sudo python3 scripts/bench_real.py --backend socketcan --can can0 --measured 1.982
```

偏差仍在 0.5% 以上，就按厂家说明书调 `linear_correction_factor`（步骤见
`docs/can_driver.md` 第六节）；角度偏差调 `wheel_track_4wd`。

## 6. 收尾（顺序别反）

```bash
sudo ip link set can0 down
# 然后：关驱动器电源 → 关总开关（先软关机再断电，见说明书）
```

脚本结束时已经自动发过零速与失能；但**断电前确认四个轮子都静止**。

## 7. 机械臂第一次上电（和底盘分开做）

底盘跑通之后再动臂。**第一次一定单独做，车里不放东西，人手不离急停。**

1. 确认控制柜 IP（示教器：设置 → 网络），与跑虚拟机的电脑同网段，能 `ping` 通。

2. 先跑不接臂的自检（协议层 + 运动学，26 条断言）：

```bash
ros2 run mm_arm selftest
```

3. 连上臂但**不发运动**，只看状态：

```bash
ros2 run mm_arm arm_node --ros-args -p backend:=socket -p ur_host:=<控制器IP>
```

启动日志会打印 `robotmode` 与 `safetymode`。看到 `robotmode = RUNNING`、
`safetymode = NORMAL` 才能往下走；`POWER_OFF` 说明控制柜还没上电（示教器上 power on + brake release）。

同一行还会打印 `关节限位=6 组`——那是**绝对**关节限位，越界目标会被直接丢弃，
而不是"一帧一帧挪过去"。

4. 给一个小目标，确认方向和速度：

```bash
ros2 topic pub --once /car1/arm/joint_command std_msgs/Float64MultiArray \
  "{data: [0.02, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

第一个关节应该肉眼可见地慢慢转约 1°。**转反了**说明关节方向约定和 UR 相反，
停下来改 `mm_arm/protocol.py` 的符号约定，不要靠在调用侧加负号硬凑。

顺带验一次**急停锁存**（这一条比什么都重要）：发完目标后立刻

```bash
ros2 service call /car1/arm/stop std_srvs/srv/Trigger
```

臂应该减速停下，并且**再发目标也不动**（日志出现「已锁存急停…后续关节目标全部丢弃」）。
确认无误后解除：

```bash
ros2 service call /car1/arm/reset std_srvs/srv/Trigger
```

物理急停仍是最可靠的——软急停只是"任务层卡住时别让臂继续等目标"的兜底。

5. 夹爪（前提：示教器装了 OnRobot RG2 URCap）：

```bash
ros2 topic pub --once /car1/gripper/command mm_msgs/msg/GripperCommand \
  "{position: 0.02, max_effort: 20.0}"
```

`position` 是**半开度、单位米**：0.02 m 半开度 → RG2 全宽 40 mm。应该张到 40 mm、20 N 力。
发之前先确认示教器里 `RG2()` 这个函数存在——URCap 没装的话 `RG2(...)` 会报 unknown function。

回读用 `ros2 topic echo /car1/gripper/state`。**注意这只是指令回显**，不是实测
（RG2 的实测宽度要经 URCap 的 socket 回传，本节点还没接，见 `docs/real_machine_gap.md`）——
所以"夹住没有"必须靠目视 + 后续的抬臂动作确认，不能只看这个数字。

**这一节的红线**：第一次发 `servoj` 必须有人手按急停；车里不放任何东西；
不要跳过第 3 步的状态确认直接发运动。

## 红线（任何一条都不要试）

- 没架空就给速度（哪怕 0.1 m/s）；
- 一个人在坡道上操作（电机无制动器，会溜）；
- 电池低于 45 V 还行驶；
- 把急停放在够不到的地方；
- 上电顺序颠倒（正确：总开关 → 急停复位 → 长按启动 3 s）。

## 分工（谁做什么）

| 事 | 谁 |
|---|---|
| 架空、接线、上电、按那一次 `yes`、物理调整（换线序等） | **现场的人** |
| 跑自检、读结果、判断 FAIL 原因、换参数重跑、给结论 | **可以远程代做**（虚拟机 SSH 可达即可） |
| 拆车、动电柜、改厂家固件 | **不要做**（超出范围，问老师） |
