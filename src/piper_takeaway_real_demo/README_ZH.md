# PiPER + D435 + ArUco 外卖袋搜寻、抓取、携带与平台交付真机手册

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

## 0. 分支定位、更新范围与阅读顺序

本分支为 `agent/real-takeaway-pick-place-delivery`，以已发布的
`agent/d435-aruco-handle-pick`（基线提交 `e75c185`）为直接前序，目标合并到
`47K3/piper_pick:main`。前序分支已经完成 D435 手眼标定接入、ArUco 582 提手定位、
主动九姿态搜寻和基础稳定携带；本分支把它推进为真机可执行的完整“取件—携带—搜台—
承重放置—退出—归位”闭环。

### 0.1 相对前序分支的更新

| 子系统 | 前序分支 | 本分支 |
|---|---|---|
| 抓取目标 | 提手识别后仍保留若干对准/探入实验路径 | 最终固定为 ArUco 相对 TCP 直达闭合点；取消 20 mm 对准、连续探入及配对回撤 |
| TCP 标定 | 使用提手顶点作为主要目标 | 在 `T_marker_handle` 之上叠加 `[0,+10,+15.5] mm`，得到相对码中心 `[0,+115,-35] mm` 的真实闭合目标 |
| 抬升 | 曾尝试抬升时附加俯仰 | 取消抬升俯仰偏移，闭合后直接规划到动态紧凑携带姿态 |
| 携带姿态 | 固定示教关节值或严格保持末端竖直 | 以示教 TCP 为紧凑区域，优先 joint6 `+π/2` 和基座 XOZ 平面；允许局部 X 俯仰备选，但完整验证速度、加速度、关节余量、袋底净空和碰撞 |
| joint6 门禁 | 携带、搜台、放置共享变化阈值 | 动态抓取到携带允许 `0.95 rad`；搜台和放置仍保持独立 `0.75 rad`，避免一个阶段的泛化需求削弱另一个阶段 |
| 平台识别 | 无真机交付平台闭环 | 新增侧贴 ArUco 582 平台检测、同 ID 歧义门禁、停稳采样、平台顶面解算与碰撞体 |
| 平台搜寻 | 无 | 三层相机下视姿态；每层再以受保护 SDK 轨迹令 joint1 扫描 `0/-0.45/+0.45 rad` |
| 放置候选 | 固定姿态/固定落点容易 IK 无解 | 48 个偏航（7.5° 间隔），每个偏航按 `1.0/0.5/0.0` 将落点从标定偏置向平台中心回退 |
| 承重放置 | 释放时袋体可能尚未接触平台 | 20 mm 四段模型下降后，再执行 23 mm 八段物理高度修正，平台先承重才释放 |
| 夹爪释放 | 曾出现先张到最大、再缩到目标 | 先单调打开到 11 mm 半开度，五段退出 50 mm 后才恢复 20 mm 正常开度 |
| 指尖姿态 | 目标与安全阈值相等，无跟踪余量 | 目标下俯 `0.07 rad`、全轨迹最低安全值 `0.05 rad`，保留 `0.02 rad` 跟踪裕量 |
| 速度 | 原验证慢速 | 带载放置 `0.054/0.00972`，释放后退出 `0.081/0.0243`；搜寻、抓取和携带仍用保守速度 |
| 真机记录 | rosbag 可能记录相机并占用巨大空间 | 统一无图像记录、1 GiB 分片、逐文件 zstd；实时相机观察与数据记录彻底分离 |
| 失败恢复 | 依赖操作者理解当前阶段 | 夹紧前失败自动归位；夹紧后失败保持夹持并明确请求外部支撑；程序不会自动失能机械臂 |

最后一次完整真机验证中，程序识别提手约为
`(0.4901,-0.3258,0.3341) m`，成功抓取并到达紧凑携带位；平台在最低观察层的第三个
joint1 视角锁定。靠边落点无解后，`yaw=-1.047 rad`、中心回退候选通过全部门禁，
最小边缘净空约 `7.7 mm`。水平送入、四段模型下降、八段承重下降、单调开爪、五段
轴向退出和 `safe_park` 归位均完成。

### 0.2 文档阅读顺序

- 第 1～4 节：硬件条件、标定、构建和纯观察检查；
- 第 5 节：当前活动配置的抓取、携带、搜台和放置设计；
- 第 6～8 节：READY、ROS 接口和验收判据；
- 第 9 节：从 CAN/SDK 到 MoveIt/视觉/状态机的底层实现；
- 第 10 节：可以逐终端照做的完整真机实验步骤；
- 第 11 节：安全中止、支撑、示教模式和恢复；
- 第 12 节：常见 issue、现象、根因和处理方法；
- 第 13 节：实验数据和视频发布方式。

配置的唯一真机运动源是
`src/piper_pick_demo/config/takeaway_bag_pick_real.yaml`；视觉标定和协调配置源是
`src/piper_takeaway_real_demo/config/takeaway_real_demo.yaml`。README 中出现的数值用于
解释已验证配置，执行时以这两个 YAML 的当前提交内容为准。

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
- 抓取成功后的携带优先直接规划到示教的紧凑六关节姿态。该姿态的
  `joint6=+1.5697 rad`，TCP `y` 约为 `3 mm`，接近基座 `XOZ` 平面；若完整路径
  无解，才在相同紧凑 TCP 位置尝试局部 X 轴 `±0.15...±0.60 rad` 的腕部俯仰
  备选 IK。携带阶段不再要求夹爪竖直，但仍对碰撞、joint6 终点误差和全程变化、
  速度/加速度、总关节运动量、物理关节限位余量、TCP 半径/高度、`|TCP y|` 及袋底
  净空统一门禁。当前 joint6 目标容差为 `0.15 rad`，动态抓取到携带的全程变化上限为
  `0.95 rad`，平台扫描/放置仍使用独立的 `0.75 rad` 上限；`|TCP y|` 上限为
  `40 mm`；任一条件失败都在夹紧前安全中止；
- 选中携带目标后使用低速低加速度轨迹，抵达后至少静止 `1.0 s` 才能向机器狗控制器
  发出“允许考虑行走”的上层握手。这个静态姿态检查不等于已经完成动态行走认证；
  Go2 真正迈步前仍需接入机身 IMU、足端滑移/姿态保护和机械臂跟踪误差联锁；
- 取物台碰撞体顶面由识别提手高度减去袋体/提手模型高度得到；
- 保持结束后程序降回抓取高度、释放、水平退回并进入 `safe_park`。

执行模式下，`startup_safe_park:=true`（默认值）会在确认令牌通过后等待真机反馈与
D435 碰撞模型，自动使能机械臂、解锁安全桥，并以速度/加速度缩放不超过
`0.03/0.005` 的碰撞规划回到 `safe_park`。协调器在收到
`/piper_startup_safe_park/status` 的 `READY` 前不会启动搜寻。若明确关闭该功能，才需要
手工执行：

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

九个搜索姿态仅负责寻找并锁存稳定目标，不再选择探入深度。观察器保持找到目标时的
搜索姿态并立即发布目标；抓取任务从该实测当前姿态直接规划到 ArUco 相对 TCP 闭合
点，不生成分段或连续笛卡尔探入路径，也不先回到 `safe_park`。

扫描运动中的 ArUco 帧仅用于诊断，不会中断当前轨迹。机械臂必须完整到达一个搜索
位姿，观察器才调用 `/aruco_handle_pose/reset_filter` 清除运动样本，并在该位姿静止
最多 4 秒采满 15 帧。只要形成稳定提手坐标就先缓存在基座坐标系中；不要求二维码
位于画面中央，也不由观察器订阅 `CameraInfo` 做二次投影。确认目标稳定后，机械臂保持
已完整到达的搜索姿态，将缓存坐标一次性发布到
`/piper_active_observation/target`，允许下游从当前关节状态开始抓取规划。运动模糊和运动
过程中的帧仍不会被锁存。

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
当前 v3 改为“完整到达搜索位姿—清除运动样本—静止稳定识别—缓存坐标—保持当前
搜索姿态—发布目标—后续规划”。真机仍需从低速、空袋和人工急停条件开始验证相机
延迟、搜索姿态到抓取目标的规划与制动超调。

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

### 5.4 携带后搜索侧贴 ArUco 582 平台并放置

可选的 `platform_place` 模式在 `joint6≈+1.57 rad` 的紧凑携带姿态稳定后继续执行：
保持夹爪力控锁存，让机器狗和平台保持静止；先在当前 TCP 位置观察，再依次使用
`z/局部X俯仰 = -40 mm/+0.30 rad、-80 mm/+0.60 rad` 的非竖直姿态，让腕部相机
向下覆盖高度为 `390 mm` 的平台侧码。每个姿态仍由 MoveIt 做完整带载规划；随后固定
joint2–joint6，令
joint1 依次取相对当前观察姿态的 `0/-0.45/+0.45 rad`，扩大相机方位覆盖。每次停稳
后清除运动期间的视觉样本；识别到稳定的平台顶面中心后，将长方体平台加入
MoveIt 碰撞场景，先完整规划至平台上方，再以平台法向执行完整笛卡尔下降，最后按
`11 mm` 半开度释放并沿手指插入轴反向退出，确认退出后再恢复抓取前的正常开度。任何
识别歧义、IK、完整路径、joint6
终点方向或速度/加速度、关节余量或碰撞检查失败，都会停止任务并保持夹持，不会自动失能
机械臂。

当前携带姿态会让腕部 D435 的画面相对初始抓取画面旋转约 `90°`，且相机光轴接近
水平。ArUco 角点、相机内参和 `camera_color_optical_frame -> base_link` TF 仍使用
原始图像：节点先把码姿态变换到 `base_link`，再应用 `T_marker_platform_top_center`，
因此画面滚转不会被错误计入平台偏航。下移和受控下俯仅用于让低于相机的平台侧码
进入视野；每个候选仍必须通过完整 IK、带载碰撞、joint6 `+1.57±0.15 rad`、速度和
加速度约束。识别完成后的最终放置接近仍保留既有的平台法向姿态与笛卡尔下降门禁。

joint1 方位扫视不调用 MoveIt 规划器，但也不让任务节点与轨迹桥同时发布
`/joint_commands`。任务生成只改变 joint1 的六关节五次多项式平滑目标，先以不超过
`0.04 rad` 的间隔调用 MoveIt 状态有效性服务检查整段附着袋体碰撞，再交给唯一的
PiPER 轨迹桥转发到 SDK。轨迹桥继续执行反馈新鲜度、机械臂状态、物理限位、起点
误差、逐周期步长和跟踪误差门禁，并在 arm 动作期间保持夹爪命令。任一检查、动作
结果或反馈终点失败都会停止平台任务并保持当前带载姿态，不会继续扫描或自动松爪。

长方体已实测为 `390 × 255 × 230 mm`，即顶面 `255 × 230 mm`、高度
`390 mm`；碰撞体尺寸已经填写。侧贴码几何也已确认并填写：

```text
src/piper_takeaway_real_demo/config/takeaway_real_demo.yaml
  aruco_platform_pose.marker_to_top_configured
  aruco_platform_pose.marker_to_top_xyz
  aruco_platform_pose.marker_to_top_quaternion

```

`marker_to_top_*` 表示 `T_marker_platform_top_center`：起点是侧面 ArUco 黑色区域中心，
终点是长方体顶面中心，平移分量用 ArUco 坐标系表达；旋转定义平台局部坐标系，局部
`+Z` 指向顶面外法向，局部 `+X/+Y` 对应 `0.255/0.230 m`。二维码位于
`230 × 390 mm` 侧面、中心距顶面约 `65 mm`、距一侧边缘约 `53 mm`，且打印方向
与袋体二维码一致。因此码中心到顶面中心的距离幅值为：侧向 `62 mm`、向上
`65 mm`、向平台内部 `127.5 mm`。`53 mm` 已确认为面向二维码时从左边量起；使用
与袋体相同的实际贴码轴定义后，配置为
`marker_to_top_xyz=[0.062,0.065,-0.1275]`、
`marker_to_top_quaternion=[-0.5,0.5,0.5,0.5]`。

若让 `100 mm` 宽的袋体中心与二维码的 `53 mm` 横向位置完全对齐，靠边一侧理论
余量仅约 `3 mm`。当前采用已确认的安全修正：向前送入 `120 mm`，同时从二维码
中心向平台中心横移 `17 mm`。换算为顶面中心坐标后，袋体中心为
`platform_place_offset_x=-0.0075 m`、`platform_place_offset_y=+0.045 m`，前缘和左侧
各保留 `20 mm`，后缘约保留 `35 mm`。

袋体和平台暂时共用 ID 582 时，平台码只在机械臂已经到达携带姿态后露出是正确的
操作顺序；平台检测节点在此之前保持停用，因此不会把遮住的平台码当成外卖袋。进入
平台扫描阶段后，图像内仍必须恰好只有一个 582。程序还要求候选码距
`tcp_link` 至少 `0.25 m`，用于排除被携带袋体上的码。如果两个码同时进入画面，或
唯一可见码随夹爪一起运动而落入排除半径，平台定位立即拒绝并保持夹持。实际布置时
应让袋体二维码在携带姿态背向相机或被可靠遮挡，让平台侧码单独进入扫描视野；长期
使用建议给平台更换独立 ID，从根源上消除同 ID 歧义。

尺寸与变换已经写入，但 `65/53 mm` 均为约数。首次运动前仍必须先在观察模式核对
平台顶面坐标及局部轴方向，确认碰撞体与实物重合后，平台放置入口为：

2026-08-11 的静态真机检测中，侧面二维码原始姿态给出约 `0.237 rad` 顶面倾斜。
由于该长方体已确认直立，平台节点先用 `0.30 rad` 上限排除明显错误，再保留二维码
推导的水平朝向，将顶面法向校正到 `base_link +Z`，并用校正后的轴重新计算顶面中心。
稳定结果为 `base_link=(0.60635,0.04045,0.15550) m`，12 帧位置标准差约
`0.00016 m`、偏航标准差约 `0.00081 rad`。这证明识别重复性通过；完整运动前仍需
用实物尺量确认该顶面中心坐标。6 Hz 相机对应的单姿态采样窗已设为 `4 s`，停稳后若
位姿时间比 TF 快几十毫秒，允许只读最新 TF，下一次机械臂扫描运动后仍会强制清空
全部运动期间样本。

```bash
ros2 launch piper_takeaway_real_demo \
  takeaway_vision_pick_hold.launch.py \
  start_motion_task:=true platform_place:=true \
  confirmation:=MOVE_REAL_PIPER_VISION_PICK_PLATFORM_PLACE \
  gripper_pregrasp_open:=0.020 gripper_release_open:=0.020
```

仍需等协调器进入 `READY` 后人工调用一次 `/piper_takeaway_real_demo/execute`。平台
扫描开始后机器狗不得行走；当前功能负责“机械臂基座静止时的相机搜索与放置”，不把
机器狗定位误差混入手眼坐标。实时相机画面继续通过 `rqt_image_view` 查看，统一 rosbag
仅增加 `/takeaway_platform/...` 位姿和状态话题，仍不保存任何相机图像。

平台投放采用承重脱钩流程：先在投放点上方 `20 mm` 完成水平送入，再沿平台法向分
四段下降，使刚性袋体最低边缘距测得顶面约 `2 mm`。停稳后夹爪先单调打开到
`11 mm` 半开度（约 `22 mm` 总间隙），沿 `-TCP local Z` 分五段退出 `50 mm`；
手指离开提手后才恢复到正常 `20 mm` 半开度。这样两指外缘约 `75 mm`，可穿过模型中
约 `86 mm` 的提手内孔，同时避免释放轨迹先冲到最大行程。为允许袋体接近实测投放面，
程序只在该阶段暂时移除与投放区重叠的保守取物平台平面；Go2、安装座和实测投放平台
始终参与碰撞检查，提手退出后会重新加入取物平台碰撞体。

首次承重实验显示实物最低边缘仍比模型预测高约 `20 mm`；额外下降 `18 mm` 后，现场确认
袋体已十分接近但仍未接触平台。当前真机配置因此在完成上述带袋碰撞下降后，先解除虚拟
袋体附着但继续保持物理夹爪力控，再沿平台负法向分八段额外下降 `23 mm`（相对上一轮再
下降 `5 mm`，每段约 `2.9 mm`）。该阶段只取消虚拟袋体自身的碰撞几何，机械臂、D435
和实测投放平台仍参与碰撞检查；额外下降任一段不完整都会保持夹持并中止释放和归位。
2026-08-12 真机完整实验已由现场确认物理放置成功，因此 `23 mm / 8 段` 保存为后续改变
袋体初始位置实验的固定成功基线，不再继续增加固定下降量。

后续位置泛化实验保持该几何基线，并只对放置后的时间参数做中等提速：平台锁定之后的
带载预放置、`80 mm` 向前送入、模型下降和物理下降使用 `0.045 / 0.00675` 速度/加速度
缩放（相对已验证 `0.030` 速度提高 `1.5` 倍）；释放后的 `50 mm` 五段轴向脱出使用
`0.0675 / 0.016875`（相对原 `0.045` 速度提高 `1.5` 倍）。搜寻、抓取和携带速度不变。
该配置在改变袋体初始位置后也由现场确认成功。下一轮活动配置在此基础上再小幅提高
`20%`：带载放置使用 `0.054 / 0.00972`，释放后脱出使用 `0.081 / 0.0243`；几何和
安全检查保持不变。

第二次提速试验暴露出原先“期望指尖下俯角”和“最低安全下俯角”共用 `0.05 rad`、没有
跟踪裕量的问题：预放置端点仅偏差约 `0.0044 rad` 就会在水平送入前被拒绝。当前将目标
下俯角改为 `0.07 rad`，而整条轨迹的最低安全值仍保持 `0.05 rad`，因此增加 `0.02 rad`
裕量但不降低防止夹爪挂住提手的安全门槛。

随后一次改变抓取位置的实验中，平台识别正常，但原来的 `24` 个偏航候选里仅 `16` 个
满足平台尺寸；其中 `13` 个无碰撞 IK、`2` 个关节余量不足、`1` 个未通过整轨迹稳定性，
因此机械臂在携带位保持夹持且没有执行预放置。当前将偏航分辨率提高为 `48` 个候选
（`7.5°` 间隔），并把放置 IK 的独立超时设为 `0.50 s`。每个偏航先尝试已标定的靠边落点；
若无解，再把袋体中心按 `1.0/0.5/0.0` 比例逐步移向平台中心。回退只增加可搜索的安全
落点，不降低 `5 mm` 边缘余量、物理关节余量、碰撞检查或完整带载轨迹门槛。

紧接着的新袋体朝向在夹紧前被动态携带预规划拒绝：最接近可行的 `-0.30 rad` 局部 X
俯仰候选满足 joint6 终点、速度、加速度和关节余量要求，但总关节运动量为 `5.154 rad`、
joint6 全程变化为 `0.905 rad`，略超原来的 `5.0/0.75 rad`。程序现已把动态携带的
joint6 变化从共享参数中拆出，设为 `0.95 rad`，总运动量设为 `5.25 rad`；平台搜寻和
放置继续使用 `0.75 rad`，不会随携带入口一起放宽。动态轨迹仍限制 joint6 速度
`0.10 rad/s`、加速度 `0.65 rad/s²`，并保留完整碰撞、关节余量、紧凑 TCP 和袋底净空
门禁，因此增加的是慢速可达范围，而不是瞬态运动强度。

优化后同一袋体位置的完整真机重试成功。实际携带轨迹并未用满新门槛：joint6 仅
`1.200 -> 1.570 rad`（变化 `0.370 rad`），总关节运动 `4.163 rad`。平台在最低观察姿态
锁定后，原靠边落点仍无解，但 `yaw=-1.047 rad` 的平台中心回退候选通过全部门禁，最小
边缘净空约 `7.7 mm`。随后水平送入、四段模型下降、八段 `23 mm` 承重下降、单调半开、
五段轴向退出及 `safe_park` 归位全部完成，证明回退搜索能提高位置泛化能力而无需降低
既有边缘、碰撞、关节或指尖下俯安全约束。

READY 触发仍执行目标新鲜度监管：锁存目标 `1.0 s` 后过期，而 READY 本身需要连续五个
`0.1 s` 周期，留给人工调用 `/piper_takeaway_real_demo/execute` 的窗口约为 `0.5 s`。
自动完整实验必须先启动一次性 READY 监听器，再启动/触发主动搜寻；这样监听器会在 READY
出现后立即且只调用一次。若操作者坚持看到 READY 后再手工敲服务命令，仍可能遇到
`pick_input_pose_stale`，此时机械臂不会抓取，只需重新搜寻获取新目标。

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
| `/takeaway_platform/top_center_pose_base` | `PoseStamped` | 同 ID 歧义门禁通过后的稳定平台顶面中心，仅在携带后扫描时产生 |
| `/takeaway_platform/status` | `String` JSON | 平台标定、同 ID 数量、稳定采样及拒绝原因 |
| `/piper_active_observation/target` | `PoseStamped` | 定点稳定识别后、保持当前搜索姿态发布的锁存目标 |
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

## 9. 从最底层看，真机为什么能够完成这套实验

### 9.1 硬件、坐标与数据通路

本项目不是把相机坐标直接发送给机械臂 SDK。真实数据通路是：

```text
220 V/电池供电与急停
  -> PiPER 控制器
  -> USB-CAN (can0, 1 Mbit/s)
  -> piper_single_ctrl（厂商 SDK/反馈与关节命令）
  -> /joint_states_feedback + /arm_status
  -> piper_real_trajectory_bridge（真机动作安全边界）
  -> /joint_states（供 MoveIt 当前状态监视）
  -> MoveIt move_group + KDL IK + 规划场景

D435 RGB 640x480@6 Hz
  -> aruco_ros（Marker 582 的 camera optical pose）
  -> aruco_handle_pose_node
  -> T_base_camera * T_camera_marker * T_marker_handle
  -> 稳定采样、跳变/时效/工作区门禁
  -> active_observation（需要时移动腕部相机）
  -> takeaway_pick_input（只锁存一份新鲜目标）
  -> coordinator READY/execute 门禁
  -> pick_by_xyz（完整抓取、携带、搜台和放置状态机）
  -> MoveIt FollowJointTrajectory action
  -> piper_real_trajectory_bridge
  -> /joint_commands
  -> piper_single_ctrl -> PiPER SDK -> CAN -> 电机
```

必须区分四个不同的变换：

1. `T_link6_camera_link`：2026-08-04 眼在手上的手眼外参；
2. RealSense 发布的 `camera_link -> camera_color_optical_frame`：相机内部光学坐标变换；
3. `T_marker_handle`：袋体二维码中心到提手顶点；
4. `T_marker_platform_top`：平台侧码中心到平台顶面中心及顶面局部轴。

画面在携带位旋转约 90° 不需要手工旋转像素或交换 XYZ。ArUco 使用原始图像和内参解算
`camera_color_optical_frame` 中的位姿，TF 再把它变换到 `base_link`；只要手眼外参和相机
光学 TF 正确，腕部滚转会自然进入矩阵乘法。

### 9.2 CAN、厂商驱动和真实反馈

`can_activate.sh` 把 USB-CAN 设为 `can0`、`1,000,000 bit/s`。`piper_single_ctrl` 是唯一
与 PiPER SDK 交互的 ROS 节点：它从 CAN 获取六轴、夹爪和控制器状态，并接受
`/joint_commands`。真机 launch 明确设置：

- `auto_enable=false`：启动 ROS 绝不自动使能机械臂；
- `gripper_val_mutiple=2`：MoveIt 的单侧 `0.020 m` 对应驱动约 `0.040 m` 总开幅；
- 驱动日志为 WARN：避免 50 Hz 每点 INFO 输出阻塞反馈定时器；
- 启动前扫描 `/proc`：若已有 `piper_single_ctrl`，拒绝启动第二实例。

`/joint_states_feedback` 是驱动的真实反馈，`/joint_states` 是安全桥按 MoveIt 关节命名和
夹爪倍率整理后的状态。判断机械臂到位必须看反馈，不能只看 RViz、SDK 目标值或某次服务
返回成功。

### 9.3 `piper_real_trajectory_bridge` 做了什么

MoveIt 仍把轨迹发到标准 action：

- `/arm_controller/follow_joint_trajectory`；
- `/gripper_controller/follow_joint_trajectory`。

但真机没有使用 mock `ros2_control GenericSystem`。上述 action 由安全桥实现。桥启动为
`LOCKED_STARTUP`，操作员解锁前不会向 `/joint_commands` 转发运动。收到轨迹后，它逐层
检查：

- 关节名必须完整且没有重复；
- 每个点的位置有限且在 PiPER 物理关节限位内；
- `time_from_start` 严格递增；
- 规划速度不超过 `0.35 rad/s`；
- 轨迹起点与反馈误差不超过 `0.03 rad`；
- 50 Hz 插值后的单周期命令步长不超过 `0.007 rad`；
- 运行时跟踪误差不超过 `0.20 rad`；
- 反馈年龄不超过当前 launch 的 `0.50 s`；
- `/arm_status` 正常且没有控制器错误码；
- 同一时刻只能有 arm 或 gripper 一个动作组占用命令输出。

夹爪闭合后，任务向安全桥锁存 `[enable, position, effort]`。机械臂轨迹执行期间，桥继续
周期发送同一夹爪保持命令，防止臂轨迹覆盖夹持。释放时，只有一条已经完整验证的夹爪
位置轨迹获得 action 槽后，桥才原子地把力保持交给位置轨迹；中间没有失控开爪窗口。

### 9.4 MoveIt、IK 与规划场景

MoveIt 负责的不是简单“把 TCP 移到 XYZ”，而是同时满足：

- TCP 三维位置；
- TCP 三维姿态；
- 六个物理关节范围；
- 机械臂自碰撞；
- Go2 机身、安装座、D435、取物台和交付平台碰撞；
- 附着外卖袋的尺寸和随臂运动碰撞；
- 当前真实关节状态可连续到达目标。

六轴机械臂满足完整六维 TCP 约束时几乎没有多余自由度。固定一个关节后只剩五个可调
自由度，却仍要求六维末端目标，通常成为超约束；这就是“固定更多 joint 反而更难规划”
的根因。SDK 直接发送某组 joint 值只是在关节空间插值，它不证明 TCP 目标、全路径碰撞、
速度、反馈和附着袋体均安全，所以只用于平台搜寻中经过专门限制的 joint1 单轴扫描。

“连续笛卡尔路径”表示在 TCP 空间沿一条直线离散多个小位姿，并为每个小位姿求连续 IK。
任何一个采样点无解或碰撞都会降低完成比例。本配置要求放置关键段 `100%` 完成；不能把
完成阈值降低后执行一条停在半途的真实路径。

### 9.5 ArUco 提手识别和主动搜寻

ArUco 582 黑色区域边长配置为 `0.05 m`。`aruco_ros` 用 RGB 内参和四角点估计
`T_camera_marker`；`aruco_handle_pose_node` 应用 `T_marker_handle`，再通过 TF 得到
`base_link` 提手坐标。节点需要 15 个稳定样本，并限制位置标准差、偏航标准差、单帧
平移/旋转跳变和最大年龄。

如果 `safe_park` 视野没有二维码，主动观察器执行九个已验证关节姿态。每个姿态都先由
MoveIt 规划，D435 以附着碰撞体参与检查。到位后清空运动期间样本、静止采样，找到稳定
目标后先缓存到 `base_link`；机械臂返回 `safe_park` 并确认反馈到位，才发布缓存目标。
因此相机运动模糊帧不会直接触发抓取。

### 9.6 READY、一次性目标和新鲜度监管

协调器每 0.1 s 汇总感知、目标适配器、主动观察和安全桥状态。只有连续五个周期满足全部
条件才发布 `READY`。`execute` 不直接移动机械臂，只请求 `takeaway_pick_input` 锁存当前
稳定目标，并把它发布到 `/takeaway_pick/target_pose`。等待中的 `pick_by_xyz` 只消费一次。

目标锁存后 1.0 s 过期，而 READY 本身需要约 0.5 s 稳定周期，人工看到文字后再敲命令
很容易遇到 `pick_input_pose_stale`。本分支新增
`takeaway_execute_on_ready`：先观察一次非 READY 生命周期，再对随后的新鲜 READY 调用
一次服务，成功或失败后退出。它不会复用启动前残留的 READY，也不会重复抓取。

### 9.7 直接抓取、闭合和动态携带

感知仍输出提手顶点供袋体碰撞建模；抓取节点额外施加 ArUco 坐标系 TCP 修正，直接规划
到最终闭合点。当前没有 20 mm 预对准、探入或抓取后配对回撤。到达闭合点后，程序在真正
夹紧前预规划完整携带轨迹；如果携带无解，夹爪保持打开并安全归位，避免“抓到了却无路
可走”。

携带目标以示教紧凑姿态的 TCP 为中心，优先使用 `joint6≈+π/2`、`|TCP y|<=40 mm` 的
XOZ 平面姿态；必要时尝试局部 X 轴 `±0.15...±0.60 rad` 俯仰。每个候选检查 joint6
终点误差、全程变化、速度、加速度、总关节运动、关节余量、TCP 半径/高度、袋底净空、
碰撞和完整轨迹。选中后以低速执行并停稳 1 s，再进入 10 s 保持阶段。

这个 `ARM_CARRY_READY` 只表示静止带载姿态满足机械臂门禁，不等于 Go2 已获准行走。
真正移动机器狗还必须在上层加入机身 IMU、足端滑移、步态、机械臂跟踪误差和物理急停
联锁；本次验证没有把静态平台交付结论外推为行走认证。

### 9.8 平台搜寻、同 ID 排歧和顶面解算

平台与袋体暂时共用 582。平台检测器在携带姿态稳定前保持关闭；开始搜台后要求画面中
恰好一个 582，并拒绝距 `tcp_link` 小于 `0.25 m` 的候选，防止把被携带袋体上的码当作
平台。平台侧码到顶面中心的标定为
`[0.062,0.065,-0.1275] m`、四元数 `[-0.5,0.5,0.5,0.5]`。

低平台不一定在紧凑携带位视野中，因此先执行三层 MoveIt 相机姿态：TCP Z 分别为
`0/-40/-80 mm`，局部 X 俯仰分别为 `0/+0.30/+0.60 rad`。每层再执行 joint1
`0/-0.45/+0.45 rad`。这个单轴动作仍发送完整六关节五次多项式目标，joint2～joint6
保持反馈值；程序按不超过 `0.04 rad` 的采样步长调用 MoveIt 状态有效性检查，再交给
安全桥，绝不是裸 SDK 瞬移。

运动中锁定的视觉结果会被丢弃；到位后重新开 4 s 静态窗口。已知平台直立时，原始侧码
姿态若小于 `0.30 rad` 误差上限，节点保留水平朝向并把平台顶面法向校正到
`base_link +Z`，避免侧码轻微倾斜把 127.5 mm 深度放大成顶面中心位置误差。

### 9.9 放置候选、承重释放和退出

程序保持袋体直立，对 48 个偏航逐一构造“预放置—20 mm 支撑上方—最终支撑”三个位姿。
每个偏航先用标定落点；无解时把袋体中心按 `1.0 -> 0.5 -> 0.0` 向平台中心收回。每个
候选仍需通过完整袋体 footprint、5 mm 边缘余量、工作区、三段碰撞 IK、物理关节余量、
预放置完整规划和带载稳定性检查。选择的是安全候选中总关节运动较小者，而不是简单使用
第一组 IK。

执行顺序为：

1. 完整关节规划到平台基座侧的预放置点；
2. 水平直线送入 80 mm，到平台上方 20 mm；
3. 沿平台法向四段下降 20 mm，使模型最低点距顶面约 2 mm；
4. 暂时解除虚拟袋体附着，但真实夹爪继续力保持；
5. 沿平台负法向八段额外下降 23 mm，补偿真实袋体/夹爪/平台高度模型误差；
6. 停稳 1 s，平台承担袋体重量；
7. 夹爪从闭合值单调打开到 11 mm 半开度；
8. 沿 `-TCP local Z` 五段退出共 50 mm；
9. 手指完全离开提手后，才恢复 20 mm 正常半开度；
10. 恢复取物台碰撞体并规划回 `safe_park`。

指尖目标向下 `0.07 rad`，整段最低允许 `0.05 rad`。该分离让控制跟踪有 0.02 rad 裕量，
同时阻止末端上翘挂住提手。任何段不足 100%、跟踪超限或碰撞都会停止后续释放；若袋体
仍在夹持，状态为 `FAILED_HOLDING`。

## 10. 完整真机实验实施步骤

### 10.1 实验前物理检查

至少两人协作：一人操作终端，一人持急停并观察夹爪、袋体和平台。第一次复现使用空袋，
Go2 四足稳定站立且不得行走。检查：

- PiPER、D435、安装支架和所有螺栓无松动；
- USB-CAN、相机 USB 线不会进入机械臂扫掠区；
- 急停有效，机械臂下方和两侧无人；
- 袋体约 `200×100×100 mm`，纸盒提手和二维码粘贴与标定一致；
- 交付平台高度 `390 mm`、顶面 `255×230 mm`，侧码位置与第 5.4 节一致；
- 抓取前只露出袋体码；到达携带位后才露出平台码；
- 外部软支撑随时可从夹点外托住袋体；
- 电脑散热正常；D435 或机械臂明显过热时不开始新一轮。

### 10.2 构建与环境

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to \
  piper_takeaway_real_demo
source install/setup.bash
```

每个新终端都要 source ROS 和工作区。不要在同一行错误拼接多个 `cd` 路径，也不要在
source 脚本前启用会把未定义变量当错误的特殊 shell 选项。

### 10.3 激活并检查 CAN

```bash
cd /home/zyw/piper_pick_ws
bash can_activate.sh can0 1000000
ip -details link show can0
timeout 3 candump can0
```

接口必须为 `UP`、bitrate `1000000`，且 `candump` 有持续帧。存在多个 USB-CAN 时先用
`find_all_can_port.sh`/`ethtool -i` 识别物理 USB 地址，再把地址作为脚本第三参数；不得
猜测接口。没有 CAN 帧时不要启动运动节点。

### 10.4 终端 A：启动底层真机、MoveIt 和 D435（不启动任务）

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash

ros2 launch piper_takeaway_real_demo \
  takeaway_vision_pick_hold.launch.py \
  start_real_system:=true start_realsense:=true \
  start_motion_task:=false platform_place:=true \
  active_observation:=true enable_depth:=false \
  color_profile:=640,480,6 use_rviz:=false
```

该进程应只有一个驱动、一个安全桥、一个 `move_group` 和一个 RealSense。检查：

```bash
pgrep -af 'piper_single_ctrl|piper_real_trajectory_bridge|move_group|realsense2_camera'
ros2 topic echo /joint_states_feedback --once --full-length
ros2 topic echo /arm_status --once --full-length
ros2 topic echo /piper_real_trajectory_bridge/status --once --full-length
ros2 topic info /joint_commands --verbose
```

### 10.5 实时相机画面

完整实验 launch 默认设置 `show_camera_view:=true`，会自动打开订阅
`/d435/camera/color/image_raw` 的 `rqt_image_view`，保持窗口贯穿实验即可。只有明确的
无界面运行才传 `show_camera_view:=false`。若窗口被意外关闭，可用下面命令恢复：

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
ros2 run rqt_image_view rqt_image_view /d435/camera/color/image_raw
```

保持该窗口贯穿实验。它只订阅实时 RGB，不写入 rosbag。若携带阶段画面旋转约 90°，这是
腕部姿态变化，不代表 ArUco 坐标解算错误。

### 10.6 自动使能并归位安全位

终端 E 的执行 launch 默认启用 `startup_safe_park:=true`。确认机械臂周边无人员、线缆和
障碍物后启动终端 E；启动节点会依次等待 D435 碰撞体、关节反馈和正常机械臂状态，自动
使能、解锁安全桥，以低速 MoveIt 轨迹回到 `safe_park`。可在只读终端观察：

```bash
ros2 topic echo /piper_startup_safe_park/status
```

只有状态为 `READY` 且同时报告 `bridge_armed=true`、`at_safe_park=true` 后，协调器才会
允许搜寻。如果规划、执行或反馈验证失败，状态变为 `ERROR`，安全桥会重新锁定，搜寻不会
开始。这里的“开机自动归位”指每次重启真机后首次启动已确认的实验任务时自动归位；不会
在操作系统无人值守启动时擅自动作。

### 10.7 终端 C：启动无图像压缩记录

```bash
TRIAL=/home/zyw/piper_pick_ws/experiment_results/real_full_$(date +%Y%m%d_%H%M%S)
mkdir -p "$TRIAL/ros_logs"
export ROS_LOG_DIR="$TRIAL/ros_logs"

ros2 run piper_takeaway_real_demo takeaway_record_real_experiment \
  --output "$TRIAL/rosbag"
```

不要用普通 `ros2 bag record -a`，否则 RGB/深度会快速占满磁盘。实验结束用一次 Ctrl+C，
等待出现 `Compressing file` 和 `Recording stopped` 后再关闭终端。

### 10.8 终端 D：先启动一次性 READY 执行器

必须在任务 launch 之前运行：

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash

ros2 run piper_takeaway_real_demo takeaway_execute_on_ready \
  --timeout 300
```

该进程可以在协调服务尚未出现时等待。它先要求看到非 READY 状态，再监听新的 READY，
调用一次 `/piper_takeaway_real_demo/execute` 后退出。不要同时再手工调用 execute。

### 10.9 终端 E：启动完整任务

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash

ros2 launch piper_takeaway_real_demo \
  takeaway_vision_pick_hold.launch.py \
  start_real_system:=false start_realsense:=false \
  show_camera_view:=true startup_safe_park:=true \
  start_motion_task:=true platform_place:=true \
  active_observation:=true \
  confirmation:=MOVE_REAL_PIPER_VISION_PICK_PLATFORM_PLACE \
  lift_height:=0.05 hold_seconds:=10.0 \
  gripper_force:=1.0 \
  gripper_pregrasp_open:=0.020 \
  gripper_release_open:=0.020 \
  grasp_pitch:=1.50 lift_pitch_offset:=0.0 \
  reference_bag_yaw:=-1.57079632679 \
  return_to_zero_before_pick:=false \
  use_sim_joint_limits:=true use_rviz:=false
```

`start_real_system=false` 和 `start_realsense=false` 非常重要：底层与相机已经在终端 A，重复
启动会造成 CAN 命令源冲突或相机 `Device or resource busy`。

### 10.10 实验中应该观察什么

另开只读终端：

```bash
ros2 topic echo /piper_takeaway_real_demo/status
ros2 topic echo /piper_active_observation/status
ros2 topic echo /pick_takeaway_bag/carry_status
ros2 topic echo /takeaway_platform/status
```

正常关键状态为：

```text
STARTUP_SAFE_PARK: WAITING -> ENABLING -> ARMING_BRIDGE
                  -> PLANNING -> MOVING -> READY
DEMO: WAITING
-> STARTING_OBSERVATION / OBSERVING
-> READY
-> TARGET_SENT
-> 抓取点到位
-> ARM_CARRY_READY / 10 s hold
-> PLATFORM_SEARCHING
-> PLATFORM_FOUND
-> 支撑下降 / 物理高度修正
-> 夹爪半开 / 轴向退出
-> Pick-place-home cycle completed
```

操作员同时目视确认：夹爪没有碰袋体；闭合后袋体未滑落；搜台时袋体不碰 Go2；23 mm
下降后平台确实承重；开爪和退出没有勾住提手；归位路径没有带动袋体。

### 10.11 正常收尾与归档

任务报告完成后，对终端 E 按 Ctrl+C；对记录器按 Ctrl+C 并等待压缩完成。保留终端 A 和
实时相机可继续下一轮；若当天结束，按第 11.3 节安全停机。验证数据：

```bash
ros2 bag info "$TRIAL/rosbag"
zstd -t "$TRIAL"/rosbag/*.zstd
du -sh "$TRIAL"
```

在 `$TRIAL/RESULT.md` 写明袋体/平台位置、目标坐标、选中的携带/放置候选、各阶段结果、
现场物理观察、失败原因和恢复动作。不要只写“成功”，也不要把 rosbag、ROS 日志或相机
视频提交到普通 Git 历史。

## 11. 中止、支撑、示教模式和安全恢复

### 11.1 夹紧前失败

IK、携带预规划、新鲜度或碰撞在夹紧前失败时，程序不闭合夹爪并尝试回 `safe_park`。
确认反馈已静止后可以停止上层任务、分析日志、重新运行 READY 执行器和新一轮搜寻。不要
因为“示教模式明显可达”就绕过规划；示教只证明某个关节终态可能可达，不证明附着袋体的
完整自动路径安全。

### 11.2 夹紧后失败：必须先明确支撑

状态出现 `FAILED_HOLDING` 时，程序刻意保持夹爪；它不会自动开爪，也不会自动失能。

1. 保持底层终端和安全桥运行；
2. 明确告知现场“需要支撑袋体”，由操作者从夹点外可靠托住；
3. 操作者回复已支撑后，调用：

```bash
ros2 service call \
  /piper_real_trajectory_bridge/release_gripper_hold \
  std_srvs/srv/Trigger "{}"
```

此服务只取消周期力保持，不会开爪。继续支撑，在 RViz 选择 `gripper` 组的 `open` 命名
目标，检查单关节计划后执行；袋体取走后，再用 MoveIt 规划到 `safe_park`。

如果操作者需要手动调整机械臂，本项目约定必须先明确告知需要失能；现场可把控制器切到
示教模式替代软件直接失能。切换前同样要支撑负载、停止活动轨迹并确认命令源唯一。程序
不得在负载悬空时擅自失能。

### 11.3 正常安全停机

机械臂空载且位于 `safe_park` 后，先锁桥并让出命令发布器：

```bash
ros2 service call \
  /piper_real_trajectory_bridge/set_execution_enabled \
  std_srvs/srv/SetBool "{data: false}"

ros2 service call \
  /piper_real_trajectory_bridge/yield_command_output \
  std_srvs/srv/Trigger "{}"
```

然后使用 `piper safe_disable.launch.py` 的 prepare/confirm 双阶段流程。`READY` 仅表示可以
在物理支撑后确认失能；没有支撑不得 confirm。若按现场约定改为控制器示教模式，应由
操作者完成模式切换并确认机械臂已被可靠支撑。最后再关闭 D435、MoveIt 和 CAN。

危险异常运动时优先使用物理急停。急停、断电或失能可能使机械臂/负载下落，不能代替
支撑。

## 12. 常见 issue：现象、根因和处理

| 现象/状态 | 常见根因 | 处理 |
|---|---|---|
| `Device or resource busy` | 重复启动 RealSense | `pgrep -af realsense2_camera`，只保留终端 A 的一个实例 |
| launch 拒绝第二个 PiPER 驱动 | 已有 `piper_single_ctrl` | 不要绕过；找到原终端并正常 Ctrl+C，确认进程退出后重启 |
| rqt 没画面或仍是仿真画面 | 订阅了 `/camera/...`，而真机是 `/d435/...` | 明确运行 `rqt_image_view /d435/camera/color/image_raw`，确认发布者为 1 |
| 携带后画面旋转 90° | 腕部 joint6/末端姿态改变 | 正常现象；不要旋转输入图像，TF 已补偿 |
| 视野中有 582 但未识别 | 机械臂仍在运动、角点太小/模糊、曝光、停稳样本不足 | 等到位后的 4 s 静态窗口；改善照明和码平整度，不复用运动中样本 |
| 两个 582 同时出现 | 袋体和平台使用同 ID | 抓取时遮住平台码；携带后让袋码背向/遮挡，只露出平台码；长期改独立 ID |
| `pick_input_pose_stale` | READY 稳定周期吃掉一半目标寿命，人工调用太慢 | 在任务 launch 前运行 `takeaway_execute_on_ready`，重新搜寻生成新目标；旧目标绝不强制执行 |
| `Active observation is already running` | 协调器已自动启动搜寻，又手工调用 `/start` | 不要同时启动；等待当前扫描完成或先安全 stop，再开始新一轮 |
| 搜寻成功但没有抓取 | READY 触发过期、桥锁定、携带预规划在闭合前失败 | 查看 coordinator `detail` 和 pick 日志；程序不会在这些情况下自动盲目重抓 |
| 监管/反馈时间错误 | CAN/SDK/日志阻塞造成反馈间隔超过桥超时，或 action 超过允许时间 | 保持驱动 WARN、检查 CAN/USB 和 CPU；当前反馈超时 0.50 s 是针对已观察到约 0.33 s 健康间隙的裕量，不得无限增大 |
| 有时 MoveIt 成功、有时失败 | 起点、袋体偏航、IK 随机采样、碰撞余量和六维约束改变 | 记录完整起点与目标；增加安全候选而不是固定更多关节或关闭碰撞 |
| 固定 joint 后更难规划 | 六轴要满足六维 TCP，固定后自由度少于约束数 | 对不关键姿态放宽容差/候选；不要把“关节更少”误认为“问题更简单” |
| 示教可达但自动无解 | 示教只看到终态，MoveIt 还检查路径、附着袋体、相机和平台碰撞 | 保存示教姿态作为候选或 seed，仍重新做完整规划与执行门禁 |
| `No dynamic ... carry candidate` | joint6 变化、总关节运动、余量或带载路径超限 | 查看每个候选的 error/delta/vel/acc/motion；只按实测数据调整对应门槛，不整体关闭稳定检查 |
| 平台找到但没有放置 | footprint、IK、关节余量、规划或稳定性候选全部被拒绝 | 查看汇总计数；当前 48 yaw + 三个落点尺度用于提高泛化，不能降低 5 mm 边缘/碰撞门槛 |
| 笛卡尔路径只完成一部分 | 中间某个 TCP 采样无 IK 或碰撞 | 关键段要求 100%；改变预放置姿态、方向或分段，不降低执行比例 |
| 袋体距平台仍约 20 mm | 碰撞模型与真实纸盒/夹爪/平台高度存在系统误差 | 当前已验证 23 mm/8 段物理修正；换硬件或平台必须重新标定，不继续盲降 |
| 开爪后袋体仍挂住 | 平台未承重、末端上翘、开度/退出轴不合适 | 保持目标下俯 0.07、最低 0.05；先 11 mm 半开，再沿 `-TCP Z` 退出 50 mm |
| 释放先张最大再缩回 | 释放目标与正常开度分离或驱动倍率理解错误 | 当前原子轨迹直接到 11 mm，再退出后到 20 mm；不要发送最大行程中间点 |
| `FAILED_HOLDING` | 夹紧后任一安全检查/执行失败 | 不失能、不强拉；明确请求支撑，按第 11.2 节释放 |
| rosbag 占用巨大 | 记录了 RGB/深度或未压缩 SQLite | 只用统一记录器；历史原始数据确认压缩完整后再删除，禁止边录边删 |
| Ctrl+C 后 Python `KeyboardInterrupt`/节点 exit `-2` | launch 正常向 Python 节点发送 SIGINT 时的清理输出 | 若任务已报告 cycle completed、记录正常收尾，这是关闭噪声，不等于实验失败 |
| `A message was lost!!!` | CLI/QoS/高频反馈导致显示端丢一条 | 先看实际桥状态、反馈年龄和 rosbag；单条 CLI 提示不等于控制链丢失 |
| 相机或机械臂明显发热 | 长时间持续运行、相机流和电机保持 | 停止上层任务，空载归位；需要失能时明确通知并由操作者切示教/执行安全停机，冷却后再继续 |

程序当前是一轮一抓：主动搜寻可自动找到一次新目标，但任务失败后不会无限自动重试抓取。
这是故意的安全边界。失败后必须查看状态、确认机械臂是否持物，再决定重新搜寻、支撑释放
或调整实物。

## 13. 数据、README 视频和发布建议

### 13.1 真机遥测

Git 只保存代码、YAML、文档、测试和小型 `RESULT.md`。rosbag、ROS 日志、数据库、视频和
批量实验生成物留在 `experiment_results/` 本地或独立归档。提交前运行：

```bash
git status --short
git diff --check
find experiment_results -type f -size +20M -printf '%s %p\n' | sort -n
```

### 13.2 README 添加视频的推荐方法：封面图 + Release 资产

当前项目已经按此方式发布两段展示：

| 展示 | 时长 | Release 资产 |
|---|---:|---|
| 真机完整搜寻、抓取、携带与平台交付 | 3:09 | [播放/下载 H.264 MP4](https://github.com/47K3/piper_pick/releases/download/real-takeaway-showcase-v1/piper_real_takeaway_pick_place.mp4) |
| Gazebo + D435 仿真抓取 | 1:17 | [播放/下载 H.264 MP4](https://github.com/47K3/piper_pick/releases/download/real-takeaway-showcase-v1/piper_gazebo_takeaway_pick_place.mp4) |

仓库首页使用 `docs/media/real_takeaway_pick_place_poster.jpg` 和
`docs/media/gazebo_takeaway_pick_place_poster.jpg` 作为可点击封面。两段发布版均移除音频；
仿真源视频还从 H.264 High 4:4:4 转为更通用的 H.264 High 4:2:0。

不要把普通 MP4 直接提交进 Git 历史。推荐流程：

1. 剪掉等待时间、人员正脸、屏幕密钥、二维码以外的隐私信息和无关音频；
2. 转成浏览器兼容的 H.264/AAC 或无音频 MP4，并启用 fast-start；
3. 从视频导出一张小型 JPEG/PNG 封面，封面可以提交到 `docs/media/`；
4. PR 合并后创建一个基于 tag 的 GitHub Release，把 MP4 作为 Release asset；
5. README 用封面图片链接到 Release 的稳定下载 URL。

示例压缩：

```bash
ffmpeg -i full_experiment.mov \
  -c:v libx264 -preset medium -crf 23 \
  -pix_fmt yuv420p -movflags +faststart \
  -c:a aac -b:a 128k full_experiment_h264.mp4

ffmpeg -ss 00:00:08 -i full_experiment_h264.mp4 \
  -frames:v 1 -vf 'scale=1280:-2' \
  docs/media/real_pick_place_poster.jpg
```

创建并上传 Release（tag/name 按实际版本替换）：

```bash
gh release create real-takeaway-v1 \
  --target main \
  --title 'Real takeaway pick-place demo v1' \
  --notes 'PiPER + D435 + ArUco complete physical experiment.' \
  full_experiment_h264.mp4#完整真机实验
```

README Markdown：

```markdown
[![完整真机实验视频](docs/media/real_pick_place_poster.jpg)](
  https://github.com/47K3/piper_pick/releases/download/real-takeaway-v1/full_experiment_h264.mp4
)

[▶ 下载/播放完整真机实验（H.264 MP4）](
  https://github.com/47K3/piper_pick/releases/download/real-takeaway-v1/full_experiment_h264.mp4
)
```

实际 Markdown 中应把链接写成一行；上面换行仅为阅读。GitHub Release 单个资产必须小于
2 GiB，适合完整实验视频，也不会让每次 clone 下载视频历史。

### 13.3 其他视频方式

- PR/Issue 附件：把 `.mp4/.mov/.webm` 拖入评论框，GitHub 会生成匿名 URL；适合临时
  评审。免费计划的视频附件通常限 10 MB，且 URL 作为长期 README 资产不如 Release
  清晰可管理。浏览器兼容性优先使用 H.264。
- 小 GIF：只用于 5～10 秒、低帧率预览；控制在约 10 MB 内。GIF 没声音、体积效率低，
  完整实验不要转 GIF。
- Git LFS：只有确实要版本化视频源文件时才用。它把指针放进 Git、二进制放进 LFS，仍有
  存储/流量配额；本项目默认不用 LFS 保存每次实验。
- Bilibili/YouTube：适合公开视频和在线播放；README 保存封面和外链，同时最好在
  Release 保留与代码版本一一对应的原始验证片段。

GitHub 对普通 Git 单对象强制上限为 100 MB，并建议单对象尽量小于 1 MB；因此即使某个
MP4 小于 100 MB，也不代表应当直接提交。官方参考：
[附加文件](https://docs.github.com/zh/get-started/writing-on-github/working-with-advanced-formatting/attaching-files)、
[Releases](https://docs.github.com/en/repositories/releasing-projects-on-github/about-releases)、
[仓库限制](https://docs.github.com/en/repositories/creating-and-managing-repositories/repository-limits)、
[Git LFS](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-git-large-file-storage)。
