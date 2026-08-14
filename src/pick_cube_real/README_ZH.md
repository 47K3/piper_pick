# PiPER 真机空纸盒抓取、前方释放与逆向回程

本目录是独立 ROS 2 包 `pick_cube_real`。它使用真机反馈、MoveIt 和仓库现有的
安全轨迹桥，从 `base_link` 的 `y=-0.39 m` 附近抓取空纸盒，在 `+X` 前方指定
位置上方低速张爪释放，然后按任务航点的相反顺序返回。

> 本程序不会做高速抛掷。所谓“扔”被实现为距桌面默认 3 cm 的受控释放。
> 弹道抛掷会显著增加脱落、碰撞和纸盒轨迹不可预测的风险，未包含在本程序中。
>
> 这不是安全认证控制器。物理急停必须可立即触达，机械臂扫掠范围不得有人。
> `Ctrl+C`、ROS 服务和软件限位都不能替代物理急停。负载悬空时不得断电。

## 1. 照片判断与必须补测的数据

照片只能确认纸盒大致位于机械臂左侧，不能可靠确定 `x`、`z`、盒子尺寸、纸盒
相对底座的朝向或 TCP 姿态。用户提供的 `y=-0.39 m` 已写入默认配置；其余默认
数值最初只是便于显示航点的示例。当前配置保留了已完成真机 `pick_test` 的工作位姿，
并把用户复测的夹持宽度更新为 74 mm；任何坐标变化后仍必须重新测量和预览。

本方案按最新要求不使用提手，夹爪从上方下降，在盒顶以下 10–50 mm 处夹住两侧盒壁。
PiPER 驱动按 `joint7=0.040 m`、`gripper_val_mutiple=2` 对应 80 mm SDK 行程。当前模型
已把 `joint8` 设为 `joint7` 的反向 mimic，因此 RViz 中两指应对称运动。实测纸盒约为
`110 × 74 × 140 mm`，74 mm 边平行 `base_link` X；全开使用 0.040 m，并保留 5 mm
配置余量。

SDK 行程不能直接当作指尖接触高度处的净间距。配置使用两点线性标定：实测
`joint7=0.020/0.040 m` 时的净间距约为 `43/88 mm`，程序由此计算机械偏移和比例，
用于判断真实接触间距。最大张开时反馈饱和在约 0.03472 m，因而只有 0.040 m 全开
目标使用单独的 0.007 m 到位容差。抓取改为低力闭合模式：桥以驱动允许的最低力度
`0.5` 和 `1%` 速度朝全闭目标持续输出，纸盒接触负责阻止继续闭合。这不是纯转矩
控制，而是“闭合位置需求 + 力度上限”。程序必须从 `/joint_states` 确认夹爪确实向内
运动、在 74 mm 盒宽附近停滞且连续反馈稳定；否则自动张爪、退回且绝不抬升。仅仅
成功锁存闭合指令不算抓取成功。

运动学验证还发现：在固定的 `y=-0.39 m` 和当前盒高处，TCP 严格竖直向下不可用。
代码采用世界 Z 方向的垂直下降，同时让夹爪工具轴相对竖直向下倾斜 15°；抓取侧
`z=0.12–0.16 m`、放置侧 `z=0.15–0.18 m` 已找到 IK，且两指闭合轴保持水平。
抓取高位和放置高位现在分别计算，不再强制同高。若“夹爪轴必须 0° 严格竖直”是
硬要求，则必须改变纸盒位置或末端机构，不能放宽 joint5 限位强行执行。

需要用直尺或标定探针测量并填写：

1. `box_x`、`box_y`：纸盒底面中心在 `base_link` 中的位置；复核 `box_y=-0.39 m`。
2. `pickup_surface_z`：纸盒所在桌面相对底座原点的高度。
3. `box_size_x/y/z` 和空盒实际质量。
4. `box_grasp_width`：两指之间需要跨越的盒体宽度；默认姿态闭合轴沿世界 X，因此
   必须与 `box_size_x` 相符。当前 74 mm 纸盒使用 5 mm 配置插入裕量。
5. `gripper_calibration_*`：在 `joint7=0.020 m` 和 `0.040 m` 时，测量预定接触高度
   的实际两指净间距。只能在空载、无运动命令、人员不进入夹点的条件下使用固定量规
   或非接触读数；不可手捏已使能夹爪。
6. `grasp_x/y/z`：盒体中心附近、盒顶以下 10–50 mm 的 TCP 目标。当前盒高 0.14 m、
   桌面示例 `z=0`，因此配置为 `grasp_z=0.12 m`，即盒顶以下 20 mm。
7. `grasp_roll/pitch/yaw`：已验证的 15° 近垂直姿态；两指沿世界 X 夹盒壁。
   `place_roll/pitch/yaw` 是它绕世界 Z 轴旋转 90° 后的前方释放姿态。
8. `place_x/place_y/place_surface_z`：前方无障碍释放区。默认盒中心为
   `(0.35, 0.00)`，必须清走照片中的水瓶、线缆和散件后重新测量。

所有坐标单位为米、角度单位为弧度，且必须在 `base_link` 中测量。不要使用相机像素
或桌边作为未经标定的坐标原点。

## 2. 程序组成

- `src/pick_cube_real_node.cpp`：参数守卫、碰撞场景、夹爪锁存、抓取/释放状态机和
  逆序航点回程。
- `config/pick_cube_real.yaml`：唯一任务参数文件；默认禁止真机执行。
- `scripts/check_config.py`：无需启动 ROS 的尺寸、工作空间和派生航点检查器。
- `launch/real_system.launch.py`：真机驱动、锁定的轨迹桥、MoveIt 和 RViz；不启动
  Gazebo 或虚拟硬件，也不会自动使能电机。
- `launch/pick_cube_real.launch.py`：`preview`、`grasp_test`、`pick_test`、`full`
  四阶段任务门禁。
- `test/test_assets.py`：离线安全不变量测试。

完整阶段动作如下：

```text
当前姿态 → 张爪 → 上方预抓取 → 世界 Z 垂直下降 → 夹盒体上沿 → 垂直抬升
         → +X 前方高位 → 低速下降 → 张爪释放
         → 放置高位 → 抓取高位 → 原抓取点 → 原预抓取点 → safe_park
```

预抓取下降、抓取抬升、高位搬运和释放下降四段关节轨迹都会完整保存，释放后逐段
按时间反转重放，避免重新求 IK 时跳到另一关节支路。最后的 `safe_park` 是独立安全
停放动作，不冒充“严格逆轨迹”。

## 3. 构建与离线测试

打开终端：

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select piper piper_msgs \
  piper_with_gripper_moveit pick_cube_real
source /home/zyw/piper_pick_ws/install/setup.bash
colcon test --packages-select pick_cube_real --event-handlers console_direct+
colcon test-result --verbose
```

如果 `piper`、MoveIt 包已经构建，也可以只构建 `pick_cube_real`。代码依赖仓库里的
`piper_real_trajectory_bridge`；它把 MoveIt 标准轨迹动作转换为真机驱动命令，并检查
反馈新鲜度、关节步长、跟踪误差和机械臂错误码。

## 4. 修改配置并进行离线几何检查

编辑源文件：

```bash
nano /home/zyw/piper_pick_ws/src/pick_cube_real/config/pick_cube_real.yaml
```

第一次编辑时仍让 `measurements_confirmed: false`。填完实测值后运行：

```bash
python3 /home/zyw/piper_pick_ws/src/pick_cube_real/scripts/check_config.py \
  /home/zyw/piper_pick_ws/src/pick_cube_real/config/pick_cube_real.yaml
```

检查器会打印五个派生 TCP 航点。必须满足：

- 所有航点在配置的 XYZ 工作空间内，水平半径不超过 0.58 m；
- `place_x >= +0.15 m`；
- 纸盒质量不超过本流程限定的 0.30 kg；
- `box_grasp_width == box_size_x`，且该宽度加 `minimum_insertion_clearance` 后不超过
  两点标定算出的实际全开净间距；
- `joint7` 不超过 0.040 m，乘 2 后不超过 80 mm SDK 额定行程；
- 小于 3 mm 的插入裕量必须显式启用 `flexible_carton_tight_fit`；
- 紧配模式额外限制力度不超过 0.8、单侧压缩不超过 1.5 mm、速度不超过 2%，
  笛卡尔离散步长不超过 5 mm；
- `grasp_z` 位于盒顶以下 10–50 mm，预抓取与抓取 X/Y 完全相同；
- 抬升、运输和释放高度均高于桌面，且 `PASS` 前没有任何 `ERROR`。

然后用三次独立测量的平均值复核坐标，把配置改为
`measurements_confirmed: true`，重新执行检查器。使用 `--symlink-install` 时配置通常
直接指向源文件；也可以在启动任务时显式传入
`config_file:=/home/zyw/piper_pick_ws/src/pick_cube_real/config/pick_cube_real.yaml`。

## 5. 现场清理与硬件检查

上电前完成以下事项：

1. 固定机械臂底座；清除照片中 +X 释放区和整条扫掠区里的水瓶、线缆、螺钉、盒子。
2. 将纸盒清空并称重；第一次建议使用低于 100 g 的测试盒。
3. 盒体无提手；两侧上沿平整，夹持宽度合格，盒底没有粘住桌面。不得夹封箱胶带
   翘边、开口盒的松散翻盖或已经破损的纸板。
4. 急停经过空载测试，观察员全程手持急停；控制电脑和操作者位于扫掠区外。
5. CAN 口已配置，并且没有另一个 PiPER 驱动进程。可检查：

```bash
ip -details link show can0
ps -eo pid,args | rg piper_single_ctrl
```

不要同时运行 Gazebo 抓取启动文件、`demo.launch.py` 或另一个
`start_single_piper.launch.py`。

## 6. 启动真机系统（仍不会运动）

终端 1：

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
ROS2CLI_NO_DAEMON=1 ros2 launch pick_cube_real real_system.launch.py \
  can_port:=can0 use_rviz:=true
```

必须看到 `auto-enable is OFF` 和 `trajectory bridge starts LOCKED`。终端 2 检查：

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
ROS2CLI_NO_DAEMON=1 ros2 topic echo /arm_status --once
ROS2CLI_NO_DAEMON=1 ros2 topic echo /joint_states_feedback --once
ROS2CLI_NO_DAEMON=1 ros2 topic echo /joint_states --once
ROS2CLI_NO_DAEMON=1 ros2 topic echo \
  /piper_real_trajectory_bridge/status --once
ROS2CLI_NO_DAEMON=1 ros2 topic info /joint_commands -v
```

继续前必须同时满足：`arm_status: 0`、`err_code: 0`；RViz 姿态与真机一致；
`/joint_commands` 只有安全桥一个发布者和真机驱动一个订阅者；安全桥状态为锁定。

## 7. 零运动预览

纸盒可先不放入工作区。安全桥保持锁定，在终端 2 运行：

```bash
ROS2CLI_NO_DAEMON=1 ros2 launch pick_cube_real pick_cube_real.launch.py \
  stage:=preview \
  config_file:=/home/zyw/piper_pick_ws/src/pick_cube_real/config/pick_cube_real.yaml
```

该阶段只从当前关节反馈分别规划五个目标，代码没有任何 `execute()` 调用。观察 RViz
中的桌面、纸盒、预抓取、抬升和释放目标是否合理。桌面由四块碰撞体组成，中央
`base_cutout_half_size` 正方形只避让固定底座，不是可用放置区。每个目标出现
`plan PASS` 才能继续；
单独目标可规划并不证明整条笛卡尔路径一定可执行，所以仍必须进行下一阶段。

## 8. 空载微动与桥接解锁

先移走纸盒，观察员握住急停。显式使能电机：

```bash
ROS2CLI_NO_DAEMON=1 ros2 service call /enable_srv piper_msgs/srv/Enable \
  "{enable_request: true}"
```

响应必须为 `enable_response: true`。在 RViz 中将速度和加速度都设为 1%，只规划并
执行一个不超过 1° 的单关节微动，确认方向、反馈和急停能力。然后解锁安全桥：

```bash
ROS2CLI_NO_DAEMON=1 ros2 service call \
  /piper_real_trajectory_bridge/set_execution_enabled \
  std_srvs/srv/SetBool "{data: true}"
```

必须返回 `Trajectory execution armed`。方向错误、起点跳变、RViz 不一致或通信丢帧
时立即停止，不得放入纸盒。

## 9. 夹爪净间距标定与无抬升抓取测试

当前配置已经写入非接触实测标定，但仍故意禁止抬升和完整搬运：

```yaml
gripper_gap_calibration_confirmed: true
gripper_calibration_measured_gap_1: 0.043
gripper_calibration_measured_gap_2: 0.088
force_limited_grasp: true
force_close_target_half_width: 0.0
gripper_effort: 0.5
grasp_test_completed: false
pick_test_completed: false
```

重新运行 `check_config.py`。它会检查标定比例、偏移、全开余量和夹持目标是否都在
`joint7` 范围内。随后只执行接触、不抬升的测试：

```bash
ROS2CLI_NO_DAEMON=1 ros2 launch pick_cube_real pick_cube_real.launch.py \
  stage:=grasp_test confirmation:=MOVE_REAL_CARTON_GRASP_TEST \
  config_file:=/home/zyw/piper_pick_ws/src/pick_cube_real/config/pick_cube_real.yaml
```

该阶段执行张爪、预抓取、下降、最低力度闭合和真实反馈验证；无论验证通过与否都在
桌面高度释放并逆向退回，绝不抬升。只有终端出现
`VERIFIED LOW-FORCE CARTON CONTACT`，且现场确认两指同时接触、纸板没有明显压溃后，
才能设置 `grasp_test_completed: true`。

## 10. 抓取、抬升、原位放回

纸盒放到实测位置，74 mm 窄边沿世界 X，确保两指全开后能从上方越过相对盒壁。
先确认 `grasp_test_completed: true`，再运行：

```bash
ROS2CLI_NO_DAEMON=1 ros2 launch pick_cube_real pick_cube_real.launch.py \
  stage:=pick_test confirmation:=MOVE_REAL_CARTON_PICK_TEST \
  config_file:=/home/zyw/piper_pick_ws/src/pick_cube_real/config/pick_cube_real.yaml
```

此阶段只执行：张爪、上方预抓取、世界 Z 垂直下降、0.5 低力度档夹壁、抬升、
沿同一路径降低、
原位张爪、逆向退到预抓取、`safe_park`。纸盒不会被搬到 +X 前方。

通过标准：两指同时接触相对盒壁，纸板不明显压溃；纸盒抬升时稳定；垂直下降和
退回无碰撞；终端
输出 `SUCCESS`；`arm_status` 和 `err_code` 始终为零。至少连续通过 10 次后才执行
完整阶段。完成验证后才把 `pick_test_completed` 设为 `true`。夹持不稳时停止使用该
纸盒或更换软质防滑指垫，不要直接增加夹爪力。

## 11. 完整抓取、前方释放与逆向回程

清空 +X 放置区，摆放软垫或接收纸板。确认 `place_x/place_y` 对应盒中心而不是 TCP。
再次检查安全桥为 `ARMED`，然后运行：

```bash
ROS2CLI_NO_DAEMON=1 ros2 launch pick_cube_real pick_cube_real.launch.py \
  stage:=full confirmation:=MOVE_REAL_CARTON_PICK_PLACE_REVERSE \
  config_file:=/home/zyw/piper_pick_ws/src/pick_cube_real/config/pick_cube_real.yaml
```

盒底默认在接收面上方 3 cm 时张爪，自由落距很小；随后按四个航点逆序返回。成功消息：

```text
10/10 SUCCESS: carton task and inverse waypoint return completed.
```

没有该消息、进程返回非零或机械臂未到 `safe_park` 时，不得开始下一轮。

## 12. 夹住纸盒后任务失败

节点在夹紧后发生规划、跟踪或通信失败时，会故意保留桥内夹爪锁存，终端显示
`GRIPPER HOLD REMAINS LATCHED`：

1. 不要关闭真机系统终端，不要锁桥，不要在负载悬空时断电。
2. 从夹点和机械臂外部安装可靠支撑，托住纸盒和可能下坠的机械臂。
3. 支撑确认后仅清除夹爪重复保持：

```bash
ROS2CLI_NO_DAEMON=1 ros2 service call \
  /piper_real_trajectory_bridge/release_gripper_hold \
  std_srvs/srv/Trigger "{}"
```

该服务不会张爪。继续托住纸盒，在 RViz 选择 `gripper` 组的 `open` 目标，检查只含
`joint7` 的计划后再执行。纸盒完全移走后才能恢复机械臂。危险异常运动使用物理急停，
同时注意急停/断电可能导致机械臂或负载下落。

## 13. 正常结束和下电

机械臂必须空载并位于低风险初始范围。只运行下面一条命令；程序会自动锁桥、让出
命令话题、缓慢停车并调用失能服务。命令默认使用 `ROS_DOMAIN_ID=42`；若真机驱动已
退出，会以 `auto_enable=false` 临时启动 `can0` 驱动，失能结束后自动关闭：

```bash
ROS2CLI_NO_DAEMON=1 ros2 launch piper safe_disable.launch.py \
  confirmation:=DISABLE_REAL_PIPER
```

若程序报告 `gripper hold is active`，不要绕过门禁，按第 12 节先支撑并清除锁存。
终端出现 `DISABLED` 并正常退出后，才关闭启动终端和 CAN。物理急停/电源隔离流程
以设备厂商手册为准。

## 14. 常见故障

- `measurements_confirmed is false`：仍在使用示例数据；完成测量和离线检查。
- `Bridge is not armed`：先检查真实反馈、错误码和电机使能，再显式解锁；不要绕过门禁。
- 预抓取无法规划：先调大安全高度或略微调整 TCP yaw；不要扩大工作空间边界来掩盖
  不可达目标。
- 笛卡尔 fraction 小于 98%：不会执行部分轨迹。检查当前状态是否与 RViz 一致、姿态
  是否存在奇异点、桌面/纸盒碰撞模型是否正确。
- `calibration ...`：两点读数顺序、单位或斜率不合理；不得用占位值解锁真机阶段。
- `NO VERIFIED CARTON CONTACT`：真实反馈未满足“向内运动、盒宽附近停滞、连续稳定”
  三项条件，程序已禁止抬升；检查盒体方向、对中和两指接触，不要用手辅助夹紧。
- `carton ... exceeds ... calibrated clear gap`：盒宽加余量超过实测全开净间距；不得
  通过删掉门禁或扩大 URDF 限位绕过。
- 严格竖直姿态无法规划：这是位置、高度与腕部限位的组合结果；使用当前盒高已验证的
  15° 配置，或把盒子移近后重新标定，不能放宽关节限位。
- 抬升后纸盒旋转：两指接触高度或夹持深度不一致；重新对中盒体，不要提高速度。
- 纸盒放偏：`place_x/place_y` 是盒中心；TCP 会自动加入“原盒中心到抓取 TCP”的偏移。
