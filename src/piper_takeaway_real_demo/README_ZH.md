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

现有 `piper_pick_demo` 配置不需要修改。实际袋子的参数只写入本包的
`config/takeaway_real_demo.yaml`。

## 1. 实施条件

- Ubuntu 22.04、ROS 2 Humble、MoveIt 2；
- PiPER、D435 和 2026-08-04 手眼外参仍与当前安装状态一致；
- D435 只由一个 `realsense2_camera` 实例占用；
- 使用 Marker 582，`marker_size=0.05` 表示黑色区域边长 5 cm；
- 外卖袋位于 `base_link` 候选工作区
  `x=[-0.55,0.70]`、`y=[-0.55,0.55]`、`z=[-0.35,0.40]` m，且必须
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

同一新配置底部的 `pick_takeaway_bag` 段保存真实袋体和提手尺寸、抓取偏移、接近
距离与插入深度。默认值对应现有 20×10×10 cm 外卖袋模型；实物不同只修改这里，
不要修改原来的 `takeaway_bag_pick_real.yaml`。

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
  gripper_force:=1.0 gripper_open:=0.020 \
  grasp_pitch:=2.10 lift_pitch_offset:=-0.10 \
  reference_bag_yaw:=-1.57079632679 \
  return_to_zero_before_pick:=false \
  use_sim_joint_limits:=true
```

其中：

- `lift_height` 为提手识别位置基础上的垂直抬升距离，范围 0.01–0.20 m；
- `hold_seconds` 为抬升后的静止保持时间，范围 1–120 s；
- `gripper_force` 范围 0.5–3.0；
- 若当前姿态不适合作为抓取规划起点，可传入
  `return_to_zero_before_pick:=true zero_named_target:=zero`，让同一个
  MoveIt 任务先规划到六轴零位，再使用新锁存的视觉目标继续抓取；
- 2026-08-06 低位平台真机基线使用 `grasp_pitch:=2.10`、
  `lift_pitch_offset:=-0.10` 与
  `reference_bag_yaw:=-1.57079632679`，选择袋体朝机械臂一侧的进给方向，
  并使腕部关节避开 `joint5=-1.22 rad` 的硬件边界。实测固定 2.10 rad
  俯仰只能垂直上升约 2 cm；抬升时将俯仰调整到 2.00 rad 后，5 cm 目标
  有避碰 IK。程序会先尝试带抬腕的笛卡尔抬升，不完整时自动改用同一末端
  目标的避碰 IK 关节规划；改变袋体朝向或安装几何时，应先做 MoveIt 逆解
  检查，再通过同名 launch 参数覆盖；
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

## 6. READY 条件

协调节点同时检查：

1. ArUco 提手解算状态有效且 `T_marker_handle` 已配置；
2. 目标坐标系为 `base_link`；
3. 坐标新鲜并位于新配置的工作区；
4. 真机轨迹桥 `execution_enabled=true`；
5. 关节反馈新鲜、机械臂状态正常；
6. 当前没有其他轨迹和上一轮夹爪保持；
7. 上述条件连续满足 5 个协调周期。

任一条件变化都会从 `READY` 回到 `WAITING`，状态消息中的 `detail` 给出具体原因。

## 7. 输出接口

| 接口 | 类型 | 说明 |
|---|---|---|
| `/takeaway_perception/marker_pose_camera` | `PoseStamped` | 二维码相机坐标 |
| `/takeaway_perception/handle_pose_camera` | `PoseStamped` | 提手相机坐标 |
| `/takeaway_perception/handle_pose_base` | `PoseStamped` | 稳定提手基座坐标 |
| `/piper_takeaway_real_demo/status` | `String` JSON | Demo 状态与阻塞原因 |
| `/piper_takeaway_real_demo/execute` | `Trigger` | 锁存新目标并启动一次任务 |
| `/takeaway_pick/target_pose` | `PoseStamped` | 交给 MoveIt 的提手目标 |

## 8. 首轮实验判据

- 二维码静止时 `handle_pose_base` 连续输出，无明显跳变；
- 规划采用 `handle_center`，没有再次叠加袋体到提手高度；
- 接近和插入方向与提手开口一致；
- 抬升达到设定高度后在整个 `hold_seconds` 内袋体没有持续滑落或明显摆振；
- 随后能够降回、释放、退出并到达 `safe_park`；
- `/arm_status` 与轨迹桥状态全程无错误。
