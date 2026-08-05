# D435 二维码定位、外卖袋抓取与 Go2W Agent 接口

本文对应 `unitree_go2w_agent_sdk` 主分支提交
`e11ab21d34eeea46229f42feb71aa24df0d34397`。该主分支使用
`launch_ros.py`、`robot_config.yaml`、标准 `/cmd_vel`，默认 Piper 控制不含
MoveIt。本工作区保留 MoveIt 和真机安全轨迹桥，并通过标准 ROS 2
`PoseStamped`、`Twist`、`Trigger` 和 `String` 接口与其连接。

## 1. 文件和职责

- `scripts/aruco_handle_pose_node.py`
  - 输入 `/aruco_single/pose`；
  - 计算 `T_camera_handle=T_camera_marker*T_marker_handle`；
  - 使用图像时间戳对应的 TF，把提手位姿转换到机械臂根坐标系；
  - 同时输出提手的相机坐标、原始基座坐标和稳定基座坐标；
  - 只有配置 `marker -> handle` 变换后才输出提手目标。
- `scripts/takeaway_pick_input_node.py`
  - 检查坐标系、时效和机械臂工作空间；
  - `/takeaway_pick_input/prepare` 将最新目标锁存到
    `/takeaway_pick/target_pose`；
  - 只传递坐标，不执行机械臂。
- `scripts/go2w_takeaway_gateway.py`
  - 接收合作项目使用的 `/cmd_vel`；
  - 只有连续零速度命令达到稳定时间后，才允许
    `/go2w_takeaway/prepare_pick`；
  - 不具备底盘或机械臂运动能力。
- `src/pick_by_xyz.cpp`
  - `use_perception_pose:=true` 和 `perception_pose_semantics:=handle_center`
    时从 `/takeaway_pick/target_pose` 直接读取提手中心位姿；
  - 后续仍由 MoveIt 完成预抓取、碰撞检查、直线插入、夹紧、抬升和撤离；
  - 真机 launch 的确认令牌和轨迹桥门禁仍然生效。
- `launch/go2w_takeaway_integration.launch.py`
  - 启动上述三个非运动节点；
  - 可选择同时启动 ArUco 582 检测器。

## 2. ROS 2 接口

| 方向 | 名称 | 类型 | 含义 |
|---|---|---|---|
| 检测器 → 转换器 | `/aruco_single/pose` | `geometry_msgs/PoseStamped` | 相机坐标中的二维码位姿 |
| 转换器 → 观察者 | `/takeaway_perception/handle_pose_camera` | `geometry_msgs/PoseStamped` | D435 光学坐标系中的提手中心位姿 |
| 转换器 → 观察者 | `/takeaway_perception/handle_pose_base_raw` | `geometry_msgs/PoseStamped` | 机械臂根坐标系中的原始提手位姿 |
| 转换器 → 输入门 | `/takeaway_perception/handle_pose_base` | `geometry_msgs/PoseStamped` | 稳定的提手中心位姿 |
| 转换器 → 观察者 | `/takeaway_perception/handle_status` | `std_msgs/String` JSON | 坐标、稳定性和变换配置状态 |
| 输入门 → MoveIt任务 | `/takeaway_pick/target_pose` | `geometry_msgs/PoseStamped` | 人工/Agent准备后的锁存目标 |
| Agent → 接口 | `/go2w_takeaway/prepare_pick` | `std_srvs/Trigger` | 底盘稳定后准备目标，不执行 |
| Agent → 接口 | `/go2w_takeaway/clear_pick` | `std_srvs/Trigger` | 清除准备状态 |
| 接口 → Agent | `/go2w_takeaway/status` | `std_msgs/String` JSON | `go2w_takeaway/v1` 状态 |

所有跨项目接口均为标准消息，Foxy/Humble 都有对应定义，也可由
`ros1_bridge dynamic_bridge` 自动桥接。

## 3. 先读取袋体二维码坐标

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch piper_pick_demo go2w_takeaway_integration.launch.py \
  start_aruco_detector:=true marker_id:=582 marker_size:=0.05 \
  target_frame:=base_link
```

在 `T_marker_handle` 尚未配置时先查看二维码输入和状态：

```bash
ros2 topic echo /takeaway_perception/marker_pose_camera
ros2 topic echo /takeaway_perception/handle_status
```

默认 `marker_to_handle_configured: false`，因此在填写实测变换前不会生成提手目标。

## 4. 测量二维码到提手的变换

二维码必须刚性固定在袋子或刚性测试夹具上。配置量定义为：

```text
T_marker_handle
```

即“提手中心坐标系在二维码坐标系中的位姿”。在
`config/takeaway_perception.yaml` 中填写：

```yaml
marker_to_handle_configured: true
marker_to_handle_xyz: [x, y, z]
marker_to_handle_quaternion: [qx, qy, qz, qw]
```

修改后重启接口，检查：

```bash
ros2 topic echo /takeaway_perception/handle_pose_camera
ros2 topic echo /takeaway_perception/handle_pose_base
```

在真实外卖袋上，柔性袋体会让二维码与提手的相对关系变化。二维码方案适合刚性
夹具和基线测试；正式袋体还需要提手检测或末端视觉闭环。

## 5. 将坐标交给外卖抓取程序

单机械臂固定平台测试可直接调用输入门：

```bash
ros2 service call /takeaway_pick_input/prepare std_srvs/srv/Trigger "{}"
ros2 topic echo /takeaway_pick/target_pose --once
```

Go2/Go2W 接入时，先让底盘控制器以至少 10 Hz 连续发布零速度，等待至少 1 秒：

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

ros2 service call /go2w_takeaway/prepare_pick std_srvs/srv/Trigger "{}"
```

`prepare_pick` 成功只代表目标坐标已经冻结；机械臂不会运动。

完成真机清单、重新使能驱动并解锁轨迹桥后，第一阶段仍需显式令牌：

```bash
ros2 launch piper_pick_demo takeaway_bag_pick_real.launch.py \
  stage:=pick_lift_return \
  confirmation:=MOVE_REAL_PIPER_PICK_TEST \
  use_perception_pose:=true \
  perception_pose_semantics:=handle_center \
  bag_pose_topic:=/takeaway_pick/target_pose \
  bag_pose_frame:=base_link \
  bag_pose_timeout:=10.0 bag_pose_max_age:=2.0 \
  lift_height:=0.05 gripper_force:=1.0
```

程序会先读取锁存坐标，再执行原有 MoveIt 流程；坐标输入不会直接发送给驱动。

## 6. 接入 unitree_go2w_agent_sdk main

合作仓库主分支的安全配置中保持：

```yaml
arm_module:
  enabled: false
  auto_enable: false
```

否则它会启动第二个 Piper CAN 驱动，与本工作区的 MoveIt 真机驱动冲突。建议将
合作项目 ROS 2 部分也构建在 Humble；该仓库硬件说明仍以 Foxy 为主，而本工作区
MoveIt 是 Humble。

合作仓库的组合 URDF 使用：

```text
base_link        = Go2机身
piper_base_link  = PiPER安装基座
```

因此，与合作项目组合 TF 一起运行感知接口时使用：

```bash
ros2 launch piper_pick_demo go2w_takeaway_integration.launch.py \
  target_frame:=piper_base_link
```

启动抓取程序时对应传入：

```text
bag_pose_frame:=piper_base_link
```

`pick_by_xyz` 将该数值作为 MoveIt 内部 PiPER `base_link` 的坐标使用。长期合并时应
把 MoveIt 模型根链接统一重命名为 `piper_base_link`，消除这个兼容别名。

合作仓库默认相机外参不是当前真机标定值。其 `robot_config.yaml` 必须改成：

```yaml
robot_description:
  camera_xyz: [-0.095132495458, 0.012920259279, 0.054793960284]
  camera_quaternion:
    [-0.005204711301, -0.546972678233, 0.027921389254, 0.836668510384]
```

当合作仓库负责组合 `robot_state_publisher` 和相机静态 TF 时，本工作区真机系统用：

```bash
ros2 launch piper_pick_demo piper_real_system.launch.py \
  use_external_robot_description:=true use_rviz:=true
```

该参数仅关闭重复的 Piper `robot_state_publisher`、虚拟静态根 TF 和相机静态 TF；
MoveIt、真机驱动和安全轨迹桥仍由本工作区启动。

合作项目的 `launch_ros.py` 可增加一个组件，实际命令为：

```text
ros2 launch piper_pick_demo go2w_takeaway_integration.launch.py \
  start_aruco_detector:=true target_frame:=piper_base_link
```

Agent 只需依赖 `/go2w_takeaway/prepare_pick`、`/go2w_takeaway/clear_pick` 和
`/go2w_takeaway/status`，不需要了解 MoveIt 或 PiPER CAN 指令。

## 7. 安全边界

- 接口节点永不调用 `/enable_srv`，永不解锁轨迹桥，也不发布 `/joint_commands`。
- 二维码到提手变换未配置时，不会发布提手目标。
- 目标超时、坐标系错误、超出工作空间或底盘零速度不稳定时，准备服务失败。
- 合作项目与本工作区只能有一个 Piper CAN 驱动和一个相机驱动。
- Go2实际停止还应由里程计/状态估计确认；当前接口的 `/cmd_vel` 门禁只是第一层，
  不能替代物理固定和观察员。
