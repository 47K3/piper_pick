# 袋体二维码到提手抓取坐标链

## 1. 坐标关系

二维码贴在袋体表面后，需要标定的是完整六自由度变换
`T_marker_handle`，不是单独一段欧氏距离。运行时使用：

```text
T_camera_handle = T_camera_marker * T_marker_handle

T_base_handle = T_base_camera(image_stamp) * T_camera_handle
```

眼在手上安装时：

```text
T_base_camera(t)
  = T_base_link6(q(t)) * T_link6_camera
```

第一步得到提手在 D435 光学坐标系中的位置，第二步使用图像时间戳对应的 TF
得到提手在 PiPER `base_link` 中的位置。坐标变换负责得到笛卡尔坐标，MoveIt 的
逆运动学和规划器再把 TCP 抓取位姿转换成关节轨迹。

## 2. 配置二维码到提手的变换

编辑 `config/takeaway_perception.yaml`：

```yaml
aruco_handle_pose:
  ros__parameters:
    marker_to_handle_configured: true
    marker_to_handle_xyz: [x, y, z]
    marker_to_handle_quaternion: [qx, qy, qz, qw]
```

这些数值表示“提手中心坐标系在二维码坐标系中的位姿”。`xyz` 单位是米，四元数
顺序是 ROS 的 `xyzw`。提手坐标系的偏航角应与抓取程序使用的袋体偏航角一致；
如果二维码与袋体轴线不平行，需要把这部分旋转写入四元数。

建议把袋子装到实际装载状态，至少从多个摆放姿态分别测量二维码中心到提手中心
的三维偏移并取均值。软袋变形会改变该变换；如果不同姿态的提手中心离散明显，
固定变换只能作为粗定位，后续应增加深度图或提手检测进行修正。

## 3. 启动识别与查看坐标

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch piper_pick_demo go2w_takeaway_integration.launch.py \
  start_aruco_detector:=true marker_id:=582 marker_size:=0.05 \
  target_frame:=base_link
```

分别查看相机坐标、未经稳定滤波的基座坐标和稳定抓取输入：

```bash
ros2 topic echo /takeaway_perception/handle_pose_camera
ros2 topic echo /takeaway_perception/handle_pose_base_raw
ros2 topic echo /takeaway_perception/handle_pose_base
ros2 topic echo /takeaway_perception/handle_status
```

状态必须达到：

```json
{
  "valid": true,
  "state": "valid",
  "target_semantics": "handle_center"
}
```

## 4. 把稳定提手坐标交给 MoveIt

先锁存最新的稳定坐标：

```bash
ros2 service call /takeaway_pick_input/prepare \
  std_srvs/srv/Trigger "{}"

ros2 topic echo /takeaway_pick/target_pose --once \
  --qos-durability transient_local
```

抓取程序以 `handle_center` 语义接收该位姿：

```bash
ros2 launch piper_pick_demo takeaway_bag_pick_real.launch.py \
  stage:=pick_lift_return \
  confirmation:=MOVE_REAL_PIPER_PICK_TEST \
  use_perception_pose:=true \
  perception_pose_semantics:=handle_center \
  bag_pose_topic:=/takeaway_pick/target_pose \
  bag_pose_frame:=base_link
```

在该模式下，输入的 `x/y/z` 就是提手中心。程序不会再次把袋高加到目标上；它只
根据提手中心反推出用于碰撞模型的袋体原点，然后生成预抓取、插入、夹紧和抬升
轨迹。

## 5. Go2W 坐标系

独立 PiPER 使用 `target_frame:=base_link`。接入组合模型时使用：

```text
target_frame:=piper_base_link
bag_pose_frame:=piper_base_link
```

如果全局定位系统还发布 `world -> base_link`，可以通过 TF 额外查看世界坐标；
MoveIt 抓取规划仍应使用机械臂根坐标系中的目标。

## 6. 袋体标记定位与接近规划仿真实验

完整 GUI 实验可用下面的命令复现：

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ROS_DOMAIN_ID=91 ros2 launch piper_pick_demo \
  piper_aruco_handle_plan_sim.launch.py \
  use_gui:=true use_rviz:=true execute_trajectory:=true
```

该场景把 5 cm 的 582 号 ArUco 标记贴在袋体正面，并使用已知的
`T_marker_handle = xyz(0.0, 0.09, -0.03), q(0, 0, 0, 1)` 计算提手中心。
验证节点从稳定的 `/takeaway_perception/handle_pose_base` 生成提手前方 0.16 m
的接近位姿，并交给 MoveIt 规划和执行。

2026-08-05 的实际运行结果：

```text
提手真值（base_link）:    (0.5127, 0.0324, 0.2483) m
识别值（运动完成后）:      (0.5122, 0.0327, 0.2491) m
最终位置误差:              0.000986 m
最终姿态误差:              0.008979 rad
MoveIt 规划:               success
轨迹执行:                  success
实验判定:                  validation_passed
```

机械臂运动后，同一提手在相机光学坐标系中的坐标变为约
`(0.0104, -0.0165, 0.2396) m`，而换算后的 `base_link` 坐标保持稳定。这验证了
眼在手上场景中按图像时间戳查询 TF、袋体标记到提手的刚体偏移，以及 MoveIt
接近规划这三段链路。该实验执行到“提手前方接近位”；夹爪穿入、闭合和提袋属于
后续动态袋模型抓取实验。

## 7. 融入现有 Go2 外卖袋抓取程序

仿真不使用另一套抓取程序：袋体仍是
`models/takeaway_bag_20x10x10.sdf`，抓取、抬升、搬运、放置和回零仍由
`go2_takeaway_bag_pick.launch.py` 与 `pick_by_xyz` 执行。新增的 582 号标记只是该
动态袋体表面的一个 visual；`config/takeaway_perception_go2_sim.yaml` 保存同一模型
中标记中心到提手中心的刚体变换。

先按原有流程启动 Go2 场景和 MoveIt，再在第三个终端打开识别输入：

```bash
ros2 launch piper_pick_demo go2_piper_gazebo.launch.py
ros2 launch piper_with_gripper_moveit piper_moveit.launch.py
ros2 launch piper_pick_demo go2_takeaway_bag_pick.launch.py \
  use_perception_pose:=true randomize_bag_pose:=false
```

`use_perception_pose:=false` 仍保留原来的已知坐标实验。设为 `true` 后，第三个 launch
同时启动 ArUco 识别与提手坐标变换，并让原有抓取节点从
`/takeaway_perception/handle_pose_base` 读取 `handle_center`；MoveIt 随后完成逆解、
碰撞规划和轨迹执行。

2026-08-05 完整 GUI 实验结果：

```text
袋体模型真值提手中心:      (0.4700, 0.0000, 0.1592) m
相机/TF 识别提手中心:      (0.4736, 0.0008, 0.1577) m
识别偏航角:                1.5705 rad
接近与插入笛卡尔路径:      100%
夹持力:                    8 N/指
动态抬升:                  0.120 m，100%
提袋保持测试:              3.0 s 通过
搬运腕部最大偏转:          0.006 rad
最终袋体世界坐标:          (0.2084, 0.5012, 0.3000) m
目标放置坐标:              (0.2000, 0.5000, 0.3000) m
最终 joint1..joint6:       均小于 0.0001 rad（已回零）
任务结果:                  Pick-place-home cycle completed
```

本次实验由袋体标记识别值而不是 launch 中的袋体坐标生成抓取目标，同时复用了原有
动态袋模型、稳定夹持插件和完整 Go2 搬运流程。
