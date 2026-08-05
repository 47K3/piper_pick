# D435 袋体标记定位与 Go2-PiPER 外卖抓取实验

本文说明 `agent/d435-aruco-handle-pick` 分支的实现范围、软件与模型条件、构建方法、
仿真实验步骤、真机接口和 `unitree_go2w_agent_sdk` 的协作边界。

## 1. 更新范围

本分支在已有 Go2 平台外卖袋抓取程序上增加视觉输入，没有建立第二套抓取状态机：

- 在 PiPER `link6` 上加入 D435 外观、碰撞体、彩色/对齐深度传感器和光学坐标系；
- 使用 ArUco 582、5 cm 黑色边长标记输出 `T_camera_marker`；
- 使用完整六自由度 `T_marker_handle` 计算提手中心，而不是只加一段距离；
- 按图像时间戳查询眼在手上的 `T_base_camera(t)`，输出相机系、原始基座系和稳定
  基座系提手坐标；
- 以 `handle_center` 语义把稳定坐标交给原有 `pick_by_xyz`；
- MoveIt 继续负责逆运动学、碰撞规划、水平接近、插入、夹紧、抬升、搬运、释放、
  退避和回零；
- 提供 `/cmd_vel` 静止门、目标锁存服务和 JSON 状态，供
  `unitree_go2w_agent_sdk` 调用，但接口节点本身不发送关节轨迹；
- 补充真机轨迹桥、相机碰撞模型、识别跟随、归零/失能流程及对应测试；
- 保存 2026-08-04 的 PiPER-D435 眼在手上标定结果和验证统计。

关键坐标链为：

```text
T_camera_handle = T_camera_marker * T_marker_handle
T_base_handle   = T_base_camera(image_stamp) * T_camera_handle
handle_center   -> MoveIt IK/planning -> ros2_control/真机轨迹桥
```

## 2. 软件和依赖条件

已验证的仿真环境：

- Ubuntu 22.04；
- ROS 2 Humble；
- Gazebo Classic 11；
- MoveIt 2、`ros2_control`、RViz 2；
- Python 3.10；
- `aruco_ros` 固定在 `86a0bbb76c935095334ba31682f0246efb44e148`；
- `handeye_calibration_ros` 固定在
  `f2ef3ea3a1e7df00b830a9d3600aa4143342e6f8`。

恢复第三方源码：

```bash
cd /home/zyw/piper_pick_ws
sudo apt install python3-vcstool
vcs import src < piper_pick_dependencies.repos
```

安装系统依赖并构建：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

检查：

```bash
python3 -m pytest -q src/piper_pick_demo/test
colcon test --packages-select piper_pick_demo
colcon test-result --verbose
```

本次发布前的 `piper_pick_demo` Python/资产测试结果为 `45 passed`。

## 3. 模型与视觉条件

- 动态袋模型仍为 `takeaway_bag_20x10x10.sdf`，尺寸 20×10×10 cm、质量 300 g；
- ArUco 582 黑色区域为 5×5 cm，四周各留 1 cm 白边；
- 仿真标记固定在袋体朝向相机的一面；
- 仿真 `T_marker_handle` 位于
  `config/takeaway_perception_go2_sim.yaml`；
- 真袋必须单独测量 `T_marker_handle`，并写入
  `config/takeaway_perception.yaml`；
- D435 为眼在手上安装，实际运行必须存在连续、时间戳一致的
  `base_link -> link6 -> camera_link -> camera_color_optical_frame` TF；
- 软袋形变会改变标记与提手的相对关系。固定变换适用于技术路线验证，正式部署可在
  此粗定位后增加深度图或提手检测修正。

本机标定文件位于 `calibration_results/`。15 个静止姿态验证得到平移范数误差均值
7.92 mm、最大值 11.65 mm，旋转误差均值 1.85°、最大值 3.90°。

## 4. 完整 Go2 仿真实验步骤

每个终端均执行：

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

终端 1：启动已有 Go2、PiPER、D435、取件平台和放置平台场景：

```bash
ros2 launch piper_pick_demo go2_piper_gazebo.launch.py
```

终端 2：启动原有 MoveIt 和 RViz：

```bash
ros2 launch piper_with_gripper_moveit piper_moveit.launch.py
```

等待出现 `You can start planning now!`。终端 3：生成同一个动态袋模型，并打开视觉
坐标输入：

```bash
ros2 launch piper_pick_demo go2_takeaway_bag_pick.launch.py \
  use_perception_pose:=true randomize_bag_pose:=false
```

查看图像和坐标：

```bash
ros2 run rqt_image_view rqt_image_view /camera/camera/color/image_raw
ros2 topic echo /takeaway_perception/handle_pose_camera
ros2 topic echo /takeaway_perception/handle_pose_base
ros2 topic echo /takeaway_perception/handle_status
```

正常顺序为：识别并稳定提手坐标、回零、预抓取、张开夹爪、水平接近、插入、力控
闭合、垂直抬升、保持、搬运到侧平台、释放、三段退避、回零。完成标志为：

```text
Pick-place-home cycle completed; next trial is safe to start.
```

## 5. 2026-08-05 实验结果

```text
袋体模型真值提手中心:      (0.4700, 0.0000, 0.1592) m
视觉/TF 提手中心:           (0.4736, 0.0008, 0.1577) m
识别偏航角:                1.5705 rad
接近和插入笛卡尔路径:      100%
夹持力:                    8 N/指
动态抬升:                  0.120 m，路径 100%
提袋保持:                  3.0 s 通过
搬运腕部最大偏转:          0.006 rad
袋体最终世界坐标:          (0.2084, 0.5012, 0.3000) m
目标放置坐标:              (0.2000, 0.5000, 0.3000) m
平面放置误差:              约 8.5 mm
最终 joint1..joint6:       绝对值均小于 0.0001 rad
```

上述目标来自相机识别，而不是 launch 的已知袋体坐标。视觉输出采用锁存 QoS，抓取
程序在移动相机前先取得稳定快照，之后仍执行原有 MoveIt 规划链。

## 6. 真机识别与抓取接口

启动 PiPER、MoveIt、D435 和已标定 TF：

```bash
ros2 launch piper_pick_demo piper_real_system.launch.py \
  start_realsense:=true use_rviz:=true
```

启动袋体标记到提手接口：

```bash
ros2 launch piper_pick_demo go2w_takeaway_integration.launch.py \
  start_aruco_detector:=true marker_id:=582 marker_size:=0.05 \
  target_frame:=base_link
```

将实测 `T_marker_handle` 写入配置且状态为 `valid` 后，锁存目标：

```bash
ros2 service call /takeaway_pick_input/prepare std_srvs/srv/Trigger "{}"
ros2 topic echo /takeaway_pick/target_pose --once \
  --qos-durability transient_local
```

真机抓取继续调用已有 MoveIt 任务入口，并显式指定输入语义：

```bash
ros2 launch piper_pick_demo takeaway_bag_pick_real.launch.py \
  stage:=pick_lift_return \
  confirmation:=MOVE_REAL_PIPER_PICK_TEST \
  use_perception_pose:=true \
  perception_pose_semantics:=handle_center \
  bag_pose_topic:=/takeaway_pick/target_pose \
  bag_pose_frame:=base_link
```

## 7. unitree_go2w_agent_sdk 同步分支

合作仓库的同名分支基于其自身 `main`，增加可选 `takeaway_perception` 组件。合作项目
负责统一 Go2/PiPER/相机 TF 和 `/cmd_vel`，本仓库负责 D435 标记转换、目标锁存与
MoveIt 抓取。组合模型使用 `piper_base_link` 作为提手目标坐标系。

合作配置必须指向本工作区并保持：

```yaml
arm_module:
  enabled: false
  auto_enable: false
takeaway_perception:
  enabled: true
  piper_workspace: /home/zyw/piper_pick_ws
  target_frame: piper_base_link
```

这样合作 launcher 不会创建第二个 PiPER CAN 驱动；它只启动标准 ROS 2 感知接口。
Agent 使用 `/go2w_takeaway/prepare_pick`、`/go2w_takeaway/clear_pick` 和
`/go2w_takeaway/status`，无需依赖 PiPER 私有 CAN 消息。
