# D435 + ArUco + MoveIt 二维码定位规划仿真实验

## 1. 参考仓库与 ROS 2 适配

参考资料来自
[`Agilex-College/piper/piper_moveit`](https://github.com/agilexrobotics/Agilex-College/tree/master/piper/piper_moveit)：

- `Agilex-College/piper/piper_moveit/从零到玩转Moveit机械臂控制（一）`
  给出了 PiPER 的 MoveIt 规划组、KDL、OMPL 和 MoveGroup 基本路线；
- 第二篇给出了 Gazebo 固定底座和相机传感器插件路线；
- 第三篇用 `MoveGroupInterface` 设置目标并规划。

参考实现面向 Ubuntu 20.04、ROS 1 Noetic，并使用旧版
`libgazebo_ros_openni_kinect.so`。本工作区是 ROS 2 Humble，因此使用 Gazebo
Classic 的 ROS 2 `libgazebo_ros_camera.so`，保留现有 `gazebo_ros2_control` 和
MoveIt 2 配置，不复制 ROS 1 控制器配置。

## 2. 实验数据流

```text
Gazebo D435 RGB/Depth
  -> /camera/camera/color/image_raw + camera_info
  -> aruco_ros Marker 582
  -> /aruco_single/pose
  -> TF(image stamp): camera_color_optical_frame -> base_link
  -> 8帧稳定过滤
  -> /takeaway_perception/bag_pose（仅本仿真中等于 marker pose）
  -> aruco_plan_validator
  -> MoveGroupInterface::plan()
  -> execute_trajectory=true 时 MoveGroupInterface::execute()
  -> /aruco_plan_validation/status
```

`execute_trajectory` 默认是 `false`，用于只规划；设为 `true` 后，规划成功会把
轨迹发送给 Gazebo 中的 `arm_controller`，机械臂模型会实际运动。

## 3. 相机模型

`piper_description_gazebo.xacro` 中的 D435 模型包含：

- 2026-08-04 标定的 `link6 -> camera_link` 安装位姿；
- 90 x 25 x 25 mm 可视外壳、带余量碰撞盒和 72 g 近似惯量；
- `camera_color_optical_frame` 标准光学坐标系；
- 640 x 480、30 Hz RGB/注册深度传感器；
- 与真机一致的 `/camera/camera/color/image_raw` 和 `camera_info`；
- `/camera/camera/aligned_depth_to_color/image_raw` 和点云输出。

Gazebo 相机是理想化模型，不能替代 D435 的畸变、曝光、深度空洞和 USB 稳定性
测试。

## 4. 构建与启动

实验使用独立的 ROS Domain：

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  aruco_ros piper_description piper_gazebo piper piper_pick_demo
source install/setup.bash

ROS_DOMAIN_ID=91 ros2 launch piper_pick_demo \
  piper_aruco_plan_sim.launch.py use_gui:=true use_rviz:=true \
  execute_trajectory:=true
```

需要画面时另开终端：

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
export ROS_DOMAIN_ID=91
ros2 run rqt_image_view rqt_image_view \
  /camera/camera/color/image_raw
```

查看识别坐标、规划目标和总结果：

```bash
ROS_DOMAIN_ID=91 ros2 topic echo \
  /takeaway_perception/marker_coordinates --once
ROS_DOMAIN_ID=91 ros2 topic echo \
  /takeaway_perception/coordinates --once
ROS_DOMAIN_ID=91 ros2 topic echo /aruco_plan_validation/goal_pose --once
ROS_DOMAIN_ID=91 ros2 topic echo /aruco_plan_validation/status --once \
  --qos-durability transient_local
ROS_DOMAIN_ID=91 ros2 topic echo /aruco_plan_sim/result --once
```

## 5. 判定标准

`/aruco_plan_sim/result` 必须同时满足：

- `perception_success: true`：识别位置相对 Gazebo 真值误差不超过 0.03 m；
- `plan_success: true`：MoveIt 返回非空关节轨迹；
- `motion_executed` 与启动参数一致：只规划时为 `false`，执行成功时为 `true`；
- 总状态为 `validation_passed`。

仿真配置把二维码本身临时当作目标，只用于证明感知到规划的数据链。生产配置
`takeaway_perception.yaml` 仍保持 `marker_to_bag_configured: false`；外卖袋抓取前必须
实测 `T_marker_bag`，不能把二维码中心直接当成袋把。

## 6. 与真机路线的关系

仿真通过只能说明以下环节的软件接口和坐标约定可行：

1. 相机图像可以驱动二维码检测；
2. 图像时间戳 TF 可以把目标转换到 `base_link`；
3. 稳定目标可以生成 MoveIt 可行轨迹。

它不能证明真实柔性外卖袋抓取成功。真机阶段仍需重新检查相机固定、手眼外参、
二维码到袋把变换、工作空间、碰撞场景、速度限制和轨迹桥门禁。

## 7. 2026-08-05 实测结果

在 `ROS_DOMAIN_ID=91`、无界面 Gazebo 的只规划模式下，完整链路通过：

- D435 RGB 图像约 29.6 Hz，`aruco_ros` 能持续识别 Marker 582；
- Gazebo 真值位置为 `(0.4545, 0.0314, 0.1738) m`；
- `/takeaway_perception/coordinates` 输出的位置为
  `(0.456488, 0.032257, 0.173949) m`；
- 位置误差为 `0.002145 m`，姿态误差为 `0.000072 rad`；
- 规划停靠点为 `(0.2793, 0.0107, 0.1971) m`，距二维码 `0.18 m`；
- OMPL/RRTConnect 用时 `0.0267 s`，生成 31 个轨迹点；
- `piper_pick_demo` 的 46 项测试全部通过；
- 本条记录使用默认 `execute_trajectory:=false`，只规划未执行。

总结果话题的验收记录：

```json
{
  "interface_version": "aruco_plan_sim/v1",
  "success": true,
  "state": "validation_passed",
  "perception_success": true,
  "plan_success": true,
  "motion_executed": false,
  "position_error_m": 0.002145,
  "orientation_error_rad": 0.000072,
  "max_position_error_m": 0.03
}
```

## 8. 2026-08-05 轨迹执行结果

使用 GUI 和执行模式启动：

```bash
ROS_DOMAIN_ID=91 ros2 launch piper_pick_demo \
  piper_aruco_plan_sim.launch.py use_gui:=true use_rviz:=true \
  execute_trajectory:=true
```

MoveIt 生成 31 个轨迹点，Gazebo `arm_controller` 执行约 3 秒后返回
`Goal reached`。目标 TCP 为 `(0.2793, 0.0107, 0.1963) m`，执行后 TCP 为
`(0.2792, 0.0107, 0.1962) m`。最终结果为：

```json
{
  "success": true,
  "state": "validation_passed",
  "perception_success": true,
  "plan_success": true,
  "expected_motion_executed": true,
  "motion_executed": true,
  "position_error_m": 0.001516,
  "orientation_error_rad": 0.035269
}
```
