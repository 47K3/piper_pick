# PiPER D435 二维码外卖袋抓取、抬升与稳定保持 Demo

本包是独立的真机实验入口。它不复制机械臂驱动、手眼标定或 MoveIt 抓取算法，
而是组合现有组件：

```text
D435 彩色图像
  -> aruco_ros /aruco_single/pose
  -> T_camera_marker * T_marker_handle
  -> /takeaway_perception/handle_pose_base
  -> 稳定性与工作区检查
  -> /piper_takeaway_real_demo/execute
  -> 锁存 /takeaway_pick/target_pose
  -> 现有 pick_by_xyz + MoveIt
  -> 抓取、抬升、保持、降回、释放、退避、safe_park
```

成功实验的工作区、主动搜索、袋体抓取几何和运动参数统一保存在
`piper_pick_demo/config/takeaway_bag_pick_real.yaml`；本包的
`config/takeaway_real_demo.yaml` 只保留二维码到提手的实测变换、协调器和
D435 碰撞体配置，避免两个入口的真机运动参数漂移。

## 1. 实施条件

- Ubuntu 22.04、ROS 2 Humble、MoveIt 2；
- PiPER、D435 和 2026-08-04 手眼外参仍与当前安装状态一致；
- D435 只由一个 `realsense2_camera` 实例占用；
- 使用 Marker 582，`marker_size=0.05` 表示黑色区域边长 5 cm；
- 外卖袋位于 `base_link` 候选工作区
  `x=[-0.55,0.90]`、`y=[-0.55,0.55]`、`z=[-0.35,0.65]` m，且必须
  通过 MoveIt IK 与碰撞检查；该范围允许侧向相机起始姿态和低于机械臂基座的取物台；
- 取物台高度不需要手工输入，程序从二维码、提手和袋体几何关系动态推导；
- 真机驱动反馈、MoveIt 模型与 RViz 姿态一致。

## 2. 只测量新配置

编辑：

```text
src/piper_takeaway_real_demo/config/takeaway_real_demo.yaml
```

本次按照二维码与仿真同向、二维码中心到提手顶点的正面竖直投影约 10.5 cm，已填写：

```yaml
marker_to_handle_configured: true
marker_to_handle_xyz: [0.0, 0.105, -0.0505]
marker_to_handle_quaternion: [0.7071067812, 0.0, 0.0, 0.7071067812]
```

这里是 `T_marker_handle`，不是相机到二维码的识别坐标，也不是
`link6 -> camera_link` 手眼外参。实物二维码贴在原假设的相反一侧，因此
`+0.105 m` 是二维码平面内朝提手顶点的方向，
`-0.0505 m` 是仿真袋体前表面到提手平面的深度。如果 10.5 cm 实际是空间直线
距离而不是正面竖直投影，需要重新分解这两个分量。

如果二维码重新粘贴、袋体尺寸改变或提手形变明显，需要重新测量此变换。第一次
可先查看原始二维码坐标：

```bash
ros2 topic echo /aruco_single/pose
```

真实袋体和提手尺寸、ArUco 相对 TCP 偏置、直达闭合模式、搜索轨迹和已验证运动
比例位于：

```text
src/piper_pick_demo/config/takeaway_bag_pick_real.yaml
```

默认值对应现有 20×10×10 cm 外卖袋及 2026-08-10 成功实验。实物尺寸或安装
几何变化时修改这一个通用真机配置；二维码重新粘贴时才修改本包的标定配置。

当前提手顶点标定仍是 `[0, +0.105, -0.0505] m`，以便感知和碰撞几何继续使用
真实提手顶点。抓取程序另加 ArUco 坐标系偏置 `[0, +0.010, +0.0155] m`，因此
最终 TCP 闭合目标相对二维码中心为 `[0, +0.115, -0.035] m`：沿二维码到提手
顶点的轴再前进 `10 mm`，码平面法向分量为 `-35 mm`。

## 3. 构建

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash

colcon build --symlink-install --packages-up-to \
  piper_takeaway_real_demo

source install/setup.bash
```

## 4. 观察模式：只识别和输出坐标

观察模式是默认模式，不启动抓取任务：

```bash
ros2 launch piper_takeaway_real_demo \
  takeaway_vision_pick_hold.launch.py \
  start_motion_task:=false
```

该入口默认只启动 `640x480x6` 彩色流，避免 ArUco 检测速度低于相机输入时
积压旧图像；ArUco 位姿由标记尺寸和 RGB 内参
计算，不依赖深度图。需要同时查看深度时可另加 `enable_depth:=true`。

检查相机、二维码和提手坐标：

```bash
ros2 topic hz /d435/camera/color/image_raw
ros2 run rqt_image_view rqt_image_view /d435/camera/color/image_raw
ros2 topic echo /aruco_single/pose
ros2 topic echo /takeaway_perception/handle_pose_camera
ros2 topic echo /takeaway_perception/handle_pose_base
ros2 topic echo /takeaway_perception/handle_status
ros2 topic echo /piper_takeaway_real_demo/status
```

真机 demo 将 D435 图像放在独立的 `/d435/camera/...` 命名空间，
`camera_link`、`camera_color_optical_frame` 等标定坐标系名称保持不变。
Gazebo 仍使用 `/camera/camera/...`；不要在 rqt 中用这个仿真话题查看真机。
如果 rqt 停留在旧仿真画面，可关闭旧窗口并用上面的完整命令重新打开；先用
`ros2 topic info /d435/camera/color/image_raw --verbose` 确认发布者数量为 1。

`handle_status` 应满足：

```json
{
  "valid": true,
  "marker_to_handle_configured": true,
  "target_semantics": "handle_center",
  "target_frame": "base_link"
}
```

若真机系统或 RealSense 已在其他终端启动，避免重复实例：

```bash
ros2 launch piper_takeaway_real_demo \
  takeaway_vision_pick_hold.launch.py \
  start_real_system:=false start_realsense:=false \
  start_motion_task:=false
```

## 5. 真机抓取、抬升和保持

完整入口仍在等待明确服务调用前不会发布抓取目标：

```bash
ros2 launch piper_takeaway_real_demo \
  takeaway_vision_pick_hold.launch.py \
  start_motion_task:=true \
  confirmation:=MOVE_REAL_PIPER_VISION_PICK_HOLD \
  lift_height:=0.05 hold_seconds:=10.0 \
  gripper_force:=1.0 \
  gripper_pregrasp_open:=0.020 \
  gripper_release_open:=0.020 \
  grasp_pitch:=1.50 lift_pitch_offset:=0.0 \
  reference_bag_yaw:=-1.57079632679 \
  return_to_zero_before_pick:=false \
  use_sim_joint_limits:=true
```

其中：

- `lift_height` 为提手识别位置基础上的垂直抬升距离，范围 0.01–0.20 m；
- `hold_seconds` 为抬升后的静止保持时间，范围 1–120 s；
- `gripper_pregrasp_open=0.020` 是抓取前和释放时共同使用的 MoveIt 半行程，
  驱动倍率为 2 时对应约 `40 mm` 总开幅；程序要求
  `gripper_release_open` 与其完全相等，并在释放动作中直接使用该值，避免先向
  最大行程张开再缩回；
- MoveIt 从当前安全起点直接规划到最终 TCP 闭合目标；不再生成或执行 `20 mm`
  笛卡尔对准、探入及对应的失败/释放后回撤路径；
- `gripper_force` 范围 0.5–3.0；
- 若当前姿态不适合作为抓取规划起点，可传入
  `return_to_zero_before_pick:=true zero_named_target:=zero`，让同一个
  MoveIt 任务先规划到六轴零位，再使用新锁存的视觉目标继续抓取；
- `grasp_pitch:=1.50` 与 `reference_bag_yaw:=-1.57079632679` 保留为真机
  默认值。零探入对准实验中，`lift_pitch_offset:=-0.10` 的 5 cm 提升路径仅
  完成 9.1%，备用 IK 也无解，因此当前全局配置改为
  `lift_pitch_offset:=0.0`，提升时保持闭合姿态不变；
- 抓取成功后的携带使用动态目标，不再强制到达固定六关节姿态。示教姿态只定义
  靠近机身的紧凑 TCP 区域；程序根据实际抓取姿态，在竖直轴周围枚举多个精确竖直
  IK，并对碰撞、完整路径竖直度、joint6 变化及速度/加速度、总关节运动量、物理
  关节限位余量、TCP 半径/高度和袋底净空统一评分。当前 joint6 二级上限为
  `0.75 rad`，夹爪开合轴的完整路径倾角仍不得超过 `0.30 rad`；任一条件失败都在
  夹紧前安全中止；
- 选中携带目标后使用低速低加速度轨迹，抵达后至少静止 `1.0 s` 才能向机器狗控制器
  发出“允许考虑行走”的上层握手。这个静态姿态检查不等于已经完成动态行走认证；
  Go2 真正迈步前仍需接入机身 IMU、足端滑移/姿态保护和机械臂跟踪误差联锁；
- 取物台碰撞体顶面由识别提手高度减去袋体/提手模型高度得到；
- 保持结束后程序降回抓取高度、释放、水平退回并进入 `safe_park`。

真机驱动默认不自动使能，轨迹桥默认锁定。确认反馈正常后执行：

```bash
ros2 service call /enable_srv piper_msgs/srv/Enable \
  "{enable_request: true}"

ros2 service call \
  /piper_real_trajectory_bridge/set_execution_enabled \
  std_srvs/srv/SetBool "{data: true}"
```

持续查看协调状态：

```bash
ros2 topic echo /piper_takeaway_real_demo/status
```

只有输出 `"state": "READY"` 后，执行一次：

```bash
ros2 service call /piper_takeaway_real_demo/execute \
  std_srvs/srv/Trigger "{}"
```

服务调用会锁存一帧新的稳定提手坐标。等待中的 `pick_by_xyz` 收到该坐标后才开始
MoveIt 规划和真机轨迹执行。一次进程只接受一次 `execute`，下次实验重新启动
launch，避免复用旧目标。

### 5.1 机器狗稳定性快速档 `fast_v1`

快速档是独立叠加配置 `config/takeaway_fast_motion.yaml`，不会覆盖上面的真机慢速
基线，也不会改变手眼外参、提手几何、工作区或关节限位。

| 参数 | 慢速基线 | `fast_v1` |
|---|---:|---:|
| 常规臂速度缩放 | 0.03 | 0.06 |
| 常规臂加速度缩放 | 0.005 | 0.010 |
| 抬升速度缩放 | 0.02 | 0.05 |
| 抬升加速度缩放 | 0.002 | 0.005 |
| PiPER SDK 臂速度 | 5% | 10% |
| 轨迹桥关节速度上限 | 0.35 rad/s | 0.35 rad/s |
| 50 Hz 单周期命令步长上限 | 0.007 rad | 0.007 rad |

启动命令：

```bash
ros2 launch piper_takeaway_real_demo \
  takeaway_fast_pick.launch.py \
  start_motion_task:=true \
  confirmation:=MOVE_REAL_PIPER_VISION_PICK_HOLD
```

该入口默认使用已经真机验证的 `5 cm` 抬升、`2.10 -> 2.00 rad` 俯仰补偿、
空袋 `1.0 N/指` 夹持和 `10 s` 保持。它仍需按本节前文手动使能 PiPER、解锁轨迹桥，
等协调状态进入 `READY` 后再调用一次 `execute`；启动文件不会自动执行这些动作。

首次稳定性试验应让 Go2 在平整、防滑地面保持站立，不同时下发步态命令，使用空袋，
确保机械臂扫掠区无人，并由另一名操作员持急停。先完整复现一次慢速基线，再运行
`fast_v1`。同时记录机械狗驱动实际发布的 IMU/机身姿态话题，以及
`/joint_states_feedback`、`/arm_status` 和
`/piper_real_trajectory_bridge/status`。验收至少包括：足端无滑移、机身姿态无发散、
无保护停机、抬升后姿态能回稳，以及机械臂没有跟踪误差锁定。不要在第一次运行时
继续提高本配置；只有取得这一级的峰值姿态偏差与稳定时间后，才能据实设计下一档。

### 5.2 `safe_park` 后主动观察 ArUco

`takeaway_fast_pick.launch.py` 默认设置 `active_observation:=true`。启动真机任务并
解锁轨迹桥后，如果二维码持续不可见，协调器会自动请求一次 MoveIt 主动观察；首次
抓取前无需先调用抓取 `execute`。状态顺序为：

```text
WAITING -> STARTING_OBSERVATION -> OBSERVING
        -> READY（找到并稳定识别）
        或 OBSERVATION_FAILED（搜索完成仍未找到）
```

一次抓取成功并返回 `safe_park` 后，`pick_by_xyz` 会发布可靠的完成状态。协调器据此
解除“抓取运动中”门禁；若此时画面中已经没有二维码，会再次触发同一套主动观察，
不会把抓取过程中两个 MoveIt 分段之间的短暂停顿误当成任务完成。找到后的状态为
`POST_PICK_TARGET_FOUND`。当前抓取程序仍是一轮一抓，因此该状态只证明“回零—主动
观察—视觉重新识别”联调成功；下一次抓取需重新启动一轮任务，不能直接再次调用旧
进程的 `execute`。

扫描只能从 `safe_park=[0,0.10,-0.10,0,0.35,0] rad` 附近启动。第一段先把
`joint5` 从 `0.35` 调到 `0`，使相机重新朝向外卖袋区域；随后 `joint1` 在
`-0.55...+0.55 rad` 间左右搜索，并在 `joint5=-0.35 rad` 再覆盖一层较高视野。
左右极限之间均插入中间位姿，不会直接执行一次 1.10 rad 横扫。所有分段都先经过
MoveIt 自碰撞、D435 附加碰撞体和物理关节约束规划，再由真机轨迹桥执行。

九个搜索姿态仅负责寻找并锁存稳定目标，不再选择探入深度。观察器回到
`safe_park` 后发布目标；抓取任务随后直接规划到 ArUco 相对 TCP 闭合点，不生成
分段或连续笛卡尔探入路径。

扫描运动中的 ArUco 帧仅用于诊断，不会中断当前轨迹。机械臂必须完整到达一个搜索
位姿，观察器才调用 `/aruco_handle_pose/reset_filter` 清除运动样本，并在该位姿静止
最多 4 秒采满 15 帧。只要形成稳定提手坐标就先缓存在基座坐标系中；不要求二维码
位于画面中央，也不由观察器订阅 `CameraInfo` 做二次投影。随后机械臂先规划并执行
回到 `safe_park`，确认回零成功后才将缓存坐标一次性发布到
`/piper_active_observation/target`，允许下游开始抓取规划。这样运动模糊、视野边缘的一帧
误检不会提前锁存，也不会让抓取规划从未知的搜索中间姿态启动。

观察状态：

```bash
ros2 topic echo /piper_active_observation/status
ros2 topic echo /piper_takeaway_real_demo/status
```

需要中止搜索时：

```bash
ros2 service call /piper_active_observation/stop \
  std_srvs/srv/Trigger "{}"
```

若起始关节不在 `safe_park` 容差内，观察器输出 `REJECTED_START_STATE` 且不运动；
若全部视角未找到二维码，最后一个规划目标返回 `safe_park` 并输出 `EXHAUSTED`。
调整二维码安装区域后，应先在 `start_motion_task:=false` 下检查画面，再修改
`config/takeaway_real_demo.yaml` 的 `scan_waypoints`。不要用扩大起始容差来绕过
未知机械臂状态。

#### Gazebo 主动观察验证

先运行不连接真机的 headless Gazebo 验证：

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
ROS_DOMAIN_ID=92 ros2 launch piper_pick_demo \
  piper_active_observation_sim.launch.py use_gui:=false use_rviz:=false
```

夹具先在参考视角右偏 `0.14 m` 生成二维码，然后回到真实 `safe_park` 再启动扫描；
抓取目标只规划、不执行。查看机器可读结果：

```bash
ROS_DOMAIN_ID=92 ros2 topic echo /active_observation_sim/result \
  std_msgs/msg/String --once --full-length
```

2026-08-08 的旧 v2 headless Gazebo 回归曾采用“运动中任意有效检测停臂”的流程。
当前 v3 改为“完整到达搜索位姿—清除运动样本—静止稳定识别—缓存坐标—回到
`safe_park`—发布目标—后续规划”。真机仍需从低速、空袋和人工急停条件开始验证
相机延迟、回零规划与制动超调。

#### Gazebo 随机位置验证

固定位置通过后，使用独立的随机试次入口。默认范围以参考视角下的相机光学坐标系
表示：水平 `x=[-0.18,0.18] m`、垂直 `y=[-0.05,0.05] m`、前向距离
`z=[0.32,0.42] m`。随机数由 `random_seed` 和 `random_trial_index` 共同确定；相同
二元组始终生成相同位置，便于复现失败试次。

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
ROS_DOMAIN_ID=92 ros2 launch piper_pick_demo \
  piper_active_observation_random_sim.launch.py \
  random_seed:=20260806 random_trial_index:=0 \
  use_gui:=false use_rviz:=false
```

下一试次保持 seed 不变并将 `random_trial_index` 改为 `1`、`2`……。最终
`/active_observation_sim/result` 除原有视觉与规划判定外，还包含
`fixture_randomized`、`random_seed`、`random_trial_index` 和
`marker_offset_camera_m`，因此每个结果都能追溯到实际生成位置。固定位置入口仍保持
`randomize_marker_pose=false`，不会被随机配置影响。

#### Gazebo 宽范围搜索

常规随机范围通过后，可使用独立的宽范围配置：相机光学坐标目标范围扩大为
`x=[-0.30,0.30] m`、`y=[-0.10,0.10] m`、`z=[0.28,0.50] m`。观察轨迹改为三层
栅格：中央层 `joint1=+/-0.90 rad`，`joint5=-0.55/+0.55 rad` 两层分别使用
`joint1=+/-0.75 rad`。左右端点之间保留中立位姿，最后返回原 `safe_park`。速度和
加速度缩放仍限制为 `0.06/0.01`。

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
ROS_DOMAIN_ID=94 GAZEBO_MASTER_URI=http://127.0.0.1:11420 \
  ros2 launch piper_pick_demo \
  piper_active_observation_wide_random_sim.launch.py \
  random_seed:=20260807 random_trial_index:=0 \
  use_gui:=true use_rviz:=true
```

该入口仍为 Gazebo plan-only。宽范围配置没有覆盖真机 YAML；完成边界和随机批量验证
前，不应把 `+/-0.90 rad` 与 `+/-0.55 rad` 搜索幅度直接复制到真机。

### 5.3 所有真机实验统一无图像压缩记录

真机实验只使用本包的记录入口，不再直接手写 `ros2 bag record`。先创建本轮实验
目录，再启动记录：

```bash
mkdir -p /home/zyw/piper_pick_ws/experiment_results/REAL_TRIAL_TIMESTAMP

ros2 run piper_takeaway_real_demo takeaway_record_real_experiment \
  --output \
  /home/zyw/piper_pick_ws/experiment_results/REAL_TRIAL_TIMESTAMP/rosbag
```

该入口强制执行以下全局策略：

- 不记录任何 D435 图像话题，包括原始 RGB 和
  `/d435/camera/color/image_raw/compressed`；`camera_info`、关节反馈、机械臂状态、
  视觉解算坐标、搜索、动态携带稳定性状态、抓取结果和 TF 仍保留；动态状态话题为
  `/pick_takeaway_bag/carry_status`，其中保存所选轨迹的倾角、joint6 运动和总关节
  运动量；
- rosbag 文件再使用 `--compression-mode file --compression-format zstd` 无损压缩；
- 未压缩的工作分片上限为 1 GiB，分片关闭后立即进入压缩队列，避免形成单个数
  GiB 的原始 SQLite 文件；
- `--extra-topic /go2/imu` 可重复使用以加入机器狗话题，但入口会拒绝误加原始或
  压缩 D435 图像话题。

实时查看相机仍使用：

```bash
ros2 run rqt_image_view rqt_image_view /d435/camera/color/image_raw
```

实时观察与实验记录相互独立：`rqt_image_view` 保留低延迟画面，但 rosbag 不保存任何
像素数据。实验结束时用一次 `Ctrl+C` 正常停止记录，并等待 zstd 压缩完成、命令退出
后再关机或移动目录；不要用 `kill -9` 中断收尾。检查结果：

```bash
ros2 bag info \
  /home/zyw/piper_pick_ws/experiment_results/REAL_TRIAL_TIMESTAMP/rosbag
```

## 6. READY 条件

协调节点同时检查：

1. ArUco 提手解算状态有效且 `T_marker_handle` 已配置；
2. 目标坐标系为 `base_link`；
3. 坐标新鲜并位于新配置的工作区；
4. 真机轨迹桥 `execution_enabled=true`；
5. 关节反馈新鲜、机械臂状态正常；
6. 当前没有其他轨迹和上一轮夹爪保持；
7. 启用主动观察时，观察状态必须为 `FOUND` 且二维码中心已通过 ROI 门禁；
8. 上述条件连续满足 5 个协调周期。

任一条件变化都会从 `READY` 回到 `WAITING`，状态消息中的 `detail` 给出具体原因。

## 7. 输出接口

| 接口 | 类型 | 说明 |
|---|---|---|
| `/takeaway_perception/marker_pose_camera` | `PoseStamped` | 二维码相机坐标 |
| `/takeaway_perception/handle_pose_camera` | `PoseStamped` | 提手相机坐标 |
| `/takeaway_perception/handle_pose_base` | `PoseStamped` | 稳定提手基座坐标 |
| `/piper_active_observation/target` | `PoseStamped` | 定点稳定识别并回到 `safe_park` 后发布的锁存目标 |
| `/piper_takeaway_real_demo/status` | `String` JSON | Demo 状态与阻塞原因 |
| `/piper_takeaway_real_demo/execute` | `Trigger` | 锁存新目标并启动一次任务 |
| `/takeaway_pick/target_pose` | `PoseStamped` | 交给 MoveIt 的提手目标 |

## 8. 首轮实验判据

- 二维码静止时 `handle_pose_base` 连续输出，无明显跳变；
- 感知继续输出真实提手顶点，最终 TCP 目标相对 ArUco 中心为
  `[0, +0.115, -0.035] m`；
- 规划直接到达闭合点，没有 20 mm 对准、探入或配对回撤；
- 抬升达到设定高度后在整个 `hold_seconds` 内袋体没有持续滑落或明显摆振；
- 随后能够降回、释放、退出并到达 `safe_park`；
- `/arm_status` 与轨迹桥状态全程无错误。
