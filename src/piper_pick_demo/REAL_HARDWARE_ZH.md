# PiPER + 固定 Go2 真机抓取/放置复现手册

这套文件复现 Gazebo 中的外卖袋抓取流程，但真机侧使用真实关节反馈、
MoveIt 和带门禁的轨迹桥。它不会启动 Gazebo、虚拟硬件或仿真抓取锁。

> 这不是安全认证控制器。急停和电源隔离必须始终可触达；Go2 必须机械
> 固定，机械臂扫掠范围、机械臂下方和袋子摆动范围内不得有人。`Ctrl+C`
> 和 ROS 服务都不能替代物理急停。负载或机械臂未被支撑时不得断电。

## 1. 文件说明

- `launch/piper_real_system.launch.py`：启动真机驱动、安全轨迹桥、
  `robot_state_publisher`、MoveIt 和 RViz；驱动不会自动使能，轨迹桥默认锁定。
- `launch/takeaway_bag_pick_real.launch.py`：分阶段真机任务启动文件，需要输入
  与阶段匹配的确认令牌。
- `config/takeaway_bag_pick_real.yaml`：真机坐标、碰撞体、低速参数和仿真得到的
  放置关节预设。
- `piper/real_trajectory_bridge.py`：把真实反馈发布到 `/joint_states`，并向 MoveIt
  提供轨迹 action；检查反馈新鲜度、状态、关节限位、起点误差、速度、步长和
  跟踪误差。

## 2. 编译和离线检查

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash

colcon build --symlink-install --packages-select \
  piper_msgs piper piper_with_gripper_moveit piper_pick_demo

source install/setup.bash

python3 -m pytest -q \
  src/piper/test/test_real_trajectory_bridge_helpers.py \
  src/piper_pick_demo/test/test_real_hardware_assets.py

colcon test --packages-select piper_pick_demo
colcon test-result --test-result-base \
  build/piper_pick_demo/test_results --verbose
```

上述编译和针对性测试必须通过。仓库原始 `piper` 驱动中存在历史 flake8/pep257
问题，因此不要用它们来代替本手册列出的针对性检查。

## 3. 真机布置和测量

第一次实验建议两人配合：一人操作终端，一人守在物理急停旁。确认：

1. PiPER 与转接座、Go2 之间全部刚性固定，线缆不会拉扯机械臂。
2. Go2 不会行走、坐下、翻滚或改变机身高度；仅软件站立不算固定。
3. 第一轮使用空袋或轻质等尺寸替代物，不直接使用正式负载。
4. 取物台和放置台不会移动，袋子摆动也不会碰到 Go2、地面或人员。
5. 在 PiPER 的 `base_link` 坐标系中重新测量：

```text
bag_x, bag_y, bag_ground_z, bag_yaw
pickup_surface_z
place_x, place_y, place_surface_z
```

仿真默认值为：

```text
袋子中心 = (0.47, 0.00, 0.00, yaw=1.57079632679)
取物台面 z = 0.00
放置台面 = (0.20, 0.50, -0.14)
```

只有真机安装几何与仿真完全一致时才能使用这些默认值。必须重新测量，不能把
房间或世界坐标系高度直接填入 `base_link` 参数。

## 4. 启动锁定状态的真机系统

先确认没有旧驱动：

```bash
pgrep -af 'piper_single_ctrl|start_single_piper.launch.py'
```

如有输出，回到启动它的终端按 `Ctrl+C`，直到再次检查没有输出。新启动文件也
会扫描 `/proc`，发现已有 `piper_single_ctrl` 时会在打开 CAN 前拒绝启动。

终端 1：

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/tmp/piper_real_logs

ros2 launch piper_pick_demo piper_real_system.launch.py \
  can_port:=can0 use_rviz:=true
```

应看到 `Physical trajectory bridge started LOCKED`。此时驱动
`auto_enable=false`，轨迹桥也未解锁，不会接受运动轨迹。

终端 2 使用相同的 source 环境，检查：

```bash
ros2 topic echo /arm_status --once
ros2 topic echo /joint_states_feedback --once
ros2 topic echo /joint_states --once
ros2 topic echo /piper_real_trajectory_bridge/status --once
ros2 topic info /joint_commands -v
```

必须同时满足：

- `arm_status: 0`、`err_code: 0`，机械臂无异常运动；
- `/joint_states` 与真实反馈姿态一致，RViz 与真机姿态一致；
- `/joint_commands` 恰好一个发布者（安全桥）和一个订阅者（真机驱动）；
- 安全桥状态为 `LOCKED_STARTUP`。

任何一项不满足都停止。不要继续使能。

## 5. 先做空载微动测试

观察员握住物理急停、工作区清空后，显式使能驱动：

```bash
ros2 service call /enable_srv piper_msgs/srv/Enable \
  "{enable_request: true}"
```

响应必须是 `enable_response: true`。然后解锁轨迹桥：

```bash
ros2 service call \
  /piper_real_trajectory_bridge/set_execution_enabled \
  std_srvs/srv/SetBool "{data: true}"
```

响应必须包含 `Trajectory execution armed`。在 RViz 中：

1. 将速度和加速度缩放都设为 1%。
2. 只规划一个相对当前位置不超过 1° 的关节目标。
3. 完整检查规划方向和路径，只执行一次。
4. 立即重新锁定：

```bash
ros2 service call \
  /piper_real_trajectory_bridge/set_execution_enabled \
  std_srvs/srv/SetBool "{data: false}"
```

方向错误、有起点跳变、RViz 姿态不一致或无法立即停止时，不得开始抓取。

## 6. 第一阶段：抓取、抬高 5 cm、放回后释放

再次确认驱动已使能并解锁安全桥。把下面所有坐标换成实测值：

```bash
ros2 launch piper_pick_demo takeaway_bag_pick_real.launch.py \
  stage:=pick_lift_return \
  confirmation:=MOVE_REAL_PIPER_PICK_TEST \
  bag_x:=0.47 bag_y:=0.00 bag_ground_z:=0.00 \
  bag_yaw:=1.57079632679 pickup_surface_z:=0.00 \
  lift_height:=0.05 gripper_force:=1.0
```

该阶段只执行：预抓取、水平插入、夹紧、抬高 5 cm、保持 3 秒、降回抓取高度、
张开、水平退回、回到 `safe_park`。它不会把袋子横向搬运。

通过标准：夹爪居中、袋把不碰导轨、抬升时袋子稳定、释放前确实降回、退出路径
无碰撞、最终停在 `safe_park`，全程 `arm_status` 和 `err_code` 为零。
轻袋连续成功至少 10 次后才进入完整放置；夹爪力只小幅增加，范围 0.5–3.0。

## 7. 完整抓取和侧向放置

仅当上一阶段重复通过、接收台位置已经实测，并确认真机安装几何与仿真关节预设
一致时执行：

```bash
ros2 launch piper_pick_demo takeaway_bag_pick_real.launch.py \
  stage:=full \
  confirmation:=MOVE_REAL_PIPER_FULL_PICK_PLACE \
  bag_x:=0.47 bag_y:=0.00 bag_ground_z:=0.00 \
  bag_yaw:=1.57079632679 pickup_surface_z:=0.00 \
  place_x:=0.20 place_y:=0.50 place_surface_z:=-0.14 \
  lift_height:=0.20 gripper_force:=1.0 \
  use_preset_place_joints:=true \
  return_to_zero_after_pick:=true
```

顺序为：当前状态 → 预抓取 → 水平接近 → 真机夹爪保持 → 动态垂直抬升 → 高位搬运
→ 释放位 → 静置 → 张开 → 沿夹爪当前局部负 Z 的水平投影向后退 3 cm
→ `safe_park`。搬运时袋子模型附着到 MoveIt
末端用于碰撞检查，但这个虚拟附着不会支撑真实袋子。

释放后的后退以夹爪实际 TCP 位姿为基准，完成 3 cm 水平分段后退后才执行
`safe_park`。首次上真实机械臂时应低速验证后退方向和间距。

成功结束的终端消息是：

```text
Pick-place-home cycle completed; next trial is safe to start.
```

进程未以 0 退出或真机未处于 `safe_park` 时，不能开始下一轮。

## 8. 抓住袋子后任务失败

任务在夹紧后失败时，真机后端保留夹爪锁存，避免软件自动丢袋：

1. 不要关闭终端 1，不要在袋子悬空时锁定或让出命令发布器。
2. 从夹点外安装可靠的外部支撑。
3. 支撑确认后清除夹爪锁存：

```bash
ros2 service call \
  /piper_real_trajectory_bridge/release_gripper_hold \
  std_srvs/srv/Trigger "{}"
```

这个服务只清除重复保持，不会突然张开夹爪。保持外部支撑，在 RViz 选择
`gripper` 组和 `open` 命名目标，检查单关节计划后再执行。袋子完全脱离后，调用
`set_execution_enabled=false` 锁定安全桥，再分析失败原因。

发生危险的异常运动时使用物理急停；同时注意急停或断电可能使机械臂或负载下落。

## 9. 正常安全下电

机械臂必须空载并位于 `safe_park`。先锁定，再让出命令话题：

```bash
ros2 service call \
  /piper_real_trajectory_bridge/set_execution_enabled \
  std_srvs/srv/SetBool "{data: false}"

ros2 service call \
  /piper_real_trajectory_bridge/yield_command_output \
  std_srvs/srv/Trigger "{}"
```

终端 3：

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash

ros2 launch piper safe_disable.launch.py \
  command_topic:=/joint_commands gripper_val_mutiple:=2
```

然后执行准备并查看状态：

```bash
ros2 service call /piper_safe_disable_node/prepare \
  std_srvs/srv/Trigger "{}"
ros2 topic echo /piper_safe_disable_node/status --once
```

状态为 `READY` 时电机仍然使能。安装带软垫的机械支撑，确认支撑可靠后才调用：

```bash
ros2 service call /piper_safe_disable_node/confirm \
  std_srvs/srv/SetBool "{data: true}"
```

确认禁用成功后再停止全部 ROS launch，并按硬件规程断电。`prepare` 被拒绝时不得
绕过检查或直接调用禁用服务。
