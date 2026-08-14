# Piper takeaway-bag handle pick on a Go2 platform

For the D435 fiducial-to-MoveIt pipeline and the standard ROS 2 interface for
`unitree_go2w_agent_sdk`, see `GO2W_TAKEAWAY_INTEGRATION_ZH.md`.

For the body-marker -> handle-centre -> existing Go2 pick/place experiment,
including the measured simulation result, see `HANDLE_PICK_PIPELINE_ZH.md`.

For the complete branch-level dependency, build, simulation, hardware and
cross-repository procedure, see
[`D435_ARUCO_HANDLE_PICK_ZH.md`](../../D435_ARUCO_HANDLE_PICK_ZH.md).

For the Gazebo D435 image -> ArUco 582 pose -> MoveIt plan-only experiment,
see [ARUCO_PLAN_SIM_ZH.md](ARUCO_PLAN_SIM_ZH.md).

This task replaces the cube target with a simulated takeaway bag. The active
bag body is 20 x 10 x 10 cm, the total model mass is 300 g, and a segmented
arch handle provides a horizontal grasp surface. The body uses ODE friction
0.8, while the reinforced handle collision segments use friction 10.0.

The Go2 scene uses Unitree's official Go2 URDF and DAE meshes under Piper,
plus a 0.44 m pickup platform under the bag. A low-profile adapter is attached
to the Go2 base in the scene URDF: its rounded saddle follows the body shell,
while a central pedestal and top flange meet Piper at world Z = 0.44 m. The
pickup surface uses the same height, so the original base-relative grasp pose
remains directly comparable with the ground-mounted baseline.

Visual reference: [LeggedManip_Lab Go2-Piper asset](https://github.com/zzzJie-Robot/LeggedManip_Lab/tree/master/source/LeggedManip_Lab/LeggedManip_Lab/assets/go2_piper).

## Change summary

This branch turns the original single lift demo into a repeatable mounted
pick-and-place experiment:

- The scene now uses Unitree's official Go2 geometry, an integrated low-profile
  Piper adapter, a rebuildable pickup platform, and a fixed side drop platform.
- The active 20 x 10 x 10 cm bag keeps a 300 g inertia while using an inset
  collision core, a flat central grasp strap, higher handle friction, and
  torsional contact parameters for more realistic contact stability.
- `stable_grasp_plugin` creates a proximity-checked, releasable fixed joint
  after the fingers physically close. It stabilizes the bag only during lift
  and transport and is removed before the gripper opens at the destination.
- The C++ task node now manages scene collisions, controller switching,
  continuous grasp effort, Cartesian lift retiming, wrist-branch checks,
  side-platform keyframes, release dwell, retreat, and pre/post-trial homing.
- The launch layer can rebuild the pickup platform and bag for every trial,
  sample bounded X/Y/yaw/platform-height values, print the effective seed, and
  reproduce all sampled values from that seed.
- MoveIt uses corrected joint-limit keys, longer KDL timeouts, no nonexistent
  Kinect updater, and explicit Go2/adapter/platform collision geometry.
- Package hooks expose the local Gazebo plugin library, while the test suite
  validates models, launch arguments, seeded sampling, installed assets,
  collision settings, and the complete task configuration.
- Carry/place scaling is `0.04` velocity and `0.004` acceleration. The dynamic
  world-Z lift uses `0.10` and `0.01` to limit grasp shock.

## Scene and model assumptions

- Bag dimensions use the SDF x/y/z axes as length/depth/height.
- The bag model origin is the centre of its bottom face.
- Its 300 g inertial centre is fixed at `(0, 0, 0.050 m)`, exactly the
  geometric centre of the 10 cm-high bag body.
- The active model is `takeaway_bag_20x10x10.sdf`; the previous larger model
  remains available as `takeaway_bag.sdf` for comparison.
- To approximate a flexible paper/plastic bag, its rigid collision core is
  inset to 18 x 8 x 8 cm while the 20 x 10 x 10 cm visual and 300 g inertia
  remain unchanged. The compliant upper 2 cm avoids unrealistic gripper-rail
  interference and the lower core still provides ground contact.
- The handle is 11 cm wide and 6 cm high. Eight segments retain the 12 mm
  round profile, while the central grasp segment is an 18 x 8 mm flat strap;
  its planar contact patch prevents the loaded bag from pivoting like a
  pendulum around a cylindrical handle.
- Gazebo ODE friction is set to 30.0 on both gripper fingers and 10.0 on all
  nine handle collision segments to resist slip during the initial turn.
- The bag is rotated pi/2 around world Z, so the handle spans world Y.
- A task-specific named pregrasp rotates joint6 by pi/2. The TCP then probes
  2 cm horizontally from rear to front, closes vertically across the handle
  with 8 N per finger, and lifts 20 cm. The TCP passes 4 cm beyond the handle
  centre so the handle sits midway along the 76.5 mm effective finger surface.
- The configured 1.65 rad (94.5 degree) near-horizontal tool pitch was selected
  by MoveIt IK scanning because the pregrasp, grasp and lifted poses are all
  reachable while joint6 remains at pi/2.
- `attach_moveit_object` is disabled by default so success depends on Gazebo
  contact physics rather than a virtual attachment.
- The Go2 links, joints, inertials, collision geometry and visual meshes come
  from Unitree's official
  [`unitree_ros`](https://github.com/unitreerobotics/unitree_ros) repository,
  source commit `aa0f5c68b5aba347bad409e71b6430407da758d7`.
- The Gazebo-specific derivative fixes the 12 leg joints in a crouched standing
  pose (`hip=0`, `thigh=0.8 rad`, `calf=-1.6 rad`), adds the visual/collision
  adapter as a fixed link, and enables static mode. The adapter was styled
  after the centred, light-alloy layout in LeggedManip_Lab's Go2-Piper asset;
  its top remains at world Z = 0.44 m.
- Static mode preserves the official articulated appearance and collision
  layout for scene-clearance checks, but it does not simulate Go2 gait,
  suspension, balance control or body disturbance.
- The pickup-platform top is at world Z = 0.44 m in a fixed trial. Its centre
  is at (0.60, 0.0), while the default bag centre is at (0.47, 0.0) relative
  to `base_link`.
- A fixed orange receiving platform is placed on Go2's left side at world
  (X=0.20, Y=0.50), with its top at world Z=0.30 m.

## Prerequisites and build

Use Ubuntu 22.04 with ROS 2 Humble, Gazebo Classic, MoveIt 2, and ros2_control.
From the repository root:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

The task can be checked without starting Gazebo:

```bash
colcon test --packages-select piper_pick_demo
colcon test-result --verbose
```

## Run the Go2-platform comparison

Use three terminals. Source both ROS Humble and this workspace in every
terminal before running its command.

Terminal 1 starts Gazebo, the official static Go2 model, its mounted Piper arm,
the randomized pickup platform, and the fixed side receiving platform:

```bash
ros2 launch piper_pick_demo go2_piper_gazebo.launch.py
```

Terminal 2 starts MoveIt:

```bash
ros2 launch piper_with_gripper_moveit piper_moveit.launch.py
```

After Gazebo and MoveIt are ready, terminal 3 spawns the bag at world Z = 0.44 m
while keeping the planning target at Z = 0 in `base_link`, then runs the pick:

```bash
ros2 launch piper_pick_demo go2_takeaway_bag_pick.launch.py
```

Wait until MoveIt prints `You can start planning now!` before starting the
third command. A clean terminal-1 launch also starts `robot_state_publisher`;
verify it with `ros2 node list` if the pick node reports that it cannot obtain
`robot_description`. Do not reuse a Gazebo server whose parent launch has
already exited, because its model publisher and helper nodes may be missing.

The expected successful completion message is:

```text
Pick-place-home cycle completed; next trial is safe to start.
```

The pick process must then exit with status 0. Check that the bag is resting
near the side-platform target and that the arm returned to zero:

```bash
gz model -m takeaway_bag -p
ros2 topic echo /joint_states --once
```

For the fixed trial, the bag bottom target is world `(0.20, 0.50, 0.30 m)`.
Small X/Y offsets are expected after the final 2 cm release. Wait for final
homing before launching another trial.

The mounted MoveIt scene uses Piper's `base_link` as its planning frame. It
adds conservative collision objects for the Go2 body, the mounting adapter,
the pickup-platform top, and the side receiving platform, and sets an explicit
arm-relative workspace. The 0.44 m world elevation therefore changes the world
transform but does not artificially expand Piper's physical joint limits. KDL
receives a longer IK search timeout for poses near the real workspace boundary.

## Randomized scene trials

Enable bounded bag X/Y/yaw and platform-height sampling with a new seed on
every launch:

```bash
ros2 launch piper_pick_demo go2_takeaway_bag_pick.launch.py \
  randomize_bag_pose:=true random_seed:=-1
```

The selected pose, platform-top height, and effective seed are printed before
the scene is respawned. Reuse that seed to reproduce all four values exactly:

```bash
ros2 launch piper_pick_demo go2_takeaway_bag_pick.launch.py \
  randomize_bag_pose:=true random_seed:=12345
```

In the Go2 wrapper, `randomize_platform_height` defaults to the value of
`randomize_bag_pose`, so the command above enables both. It can still be set
explicitly if only one type of randomization is required.

Before every Go2 pick, the arm now plans back to MoveIt's six-joint `zero`
named state and proceeds to the pregrasp only after homing succeeds. Disable
this repeat-trial reset with `return_to_zero_before_pick:=false`, or select a
different SRDF arm state with `zero_named_target:=...`.

After a successful lift, the default Go2 workflow keeps the physical grasp,
raises the bag bottom to at least 0.10 m in Piper's `base_link` in one direct
vertical move, then lets MoveIt plan directly to the reachable
side-platform region using two collision-checked joint-space keyframes. The
gripper keeps publishing its grasp force at 50 Hz while `joint1`--`joint6`
first move to the joint5-shaped high keyframe and then to the release keyframe.
It releases about 0.02 m above the platform centre, reads the actual release
TCP pose, retracts 0.03 m horizontally along the gripper's local negative-Z
axis (front to back), and only then returns the arm to `zero`. The
pick node exits only after final homing succeeds, so the next trial cannot
recreate the pickup platform around an arm left at the grasp pose. Disable the
delivery step with `place_after_pick:=false` or final homing with
`return_to_zero_after_pick:=false` only for diagnosis.

The default range keeps the bag on the platform and within a conservative
arm-relative test region: X is 0.475--0.60 m, Y is -0.07--0.07 m, yaw is
80--100 degrees, and platform-top world Z is 0.32--0.56 m. Override it when
testing wider distributions:

```bash
ros2 launch piper_pick_demo go2_takeaway_bag_pick.launch.py \
  randomize_bag_pose:=true random_seed:=-1 \
  random_bag_x_min:=0.475 random_bag_x_max:=0.60 \
  random_bag_y_min:=-0.07 random_bag_y_max:=0.07 \
  random_bag_yaw_min:=1.3963 random_bag_yaw_max:=1.7453 \
  random_platform_height_min:=0.32 random_platform_height_max:=0.56
```

Each run deletes and recreates `takeaway_pickup_platform` with a sampled
pedestal height while keeping its foot on the floor, then deletes and respawns
`takeaway_bag` on its top surface. Gazebo therefore does not need to be
restarted between trials. The same seed controls all samples, the grasp frame
rotates with bag yaw, and the sampled height is passed to MoveIt's bag target
and platform collision object.

To reset only the elevated bag between trials:

```bash
ros2 run piper_pick_demo reset_takeaway_bag.sh 0.47 0.00 0.44 1.57079632679
```

For a controlled baseline, keep the same MoveIt and grasp configuration but
start the original ground scene and ground-level pick:

```bash
ros2 launch piper_gazebo piper_gazebo.launch.py
ros2 launch piper_pick_demo takeaway_bag_pick.launch.py
```

Compare planning success, achieved Cartesian-path fraction, contact stability
and whether the bag is still held after the three-second hold test.

## Coordinate convention

The launch arguments `bag_x`, `bag_y`, `bag_ground_z`, and `bag_yaw` relocate
and rotate the bag. The fixed or sampled platform-top height is converted for
both coordinate systems:

```text
bag_world_z = platform_surface_world_z + bag_ground_z
bag_base_ground_z = platform_surface_world_z - piper_base_world_z + bag_ground_z
platform_collision_z = platform_surface_world_z - piper_base_world_z - 0.02
place_ground_z = 0.30 - piper_base_world_z
```

This separation avoids applying the 0.44 m Go2 mounting height twice. Motion,
force, dimensions and optional MoveIt attachment parameters are in
`config/takeaway_bag_pick.yaml`.

## 中文说明

Go2 场景使用宇树官方 Go2 URDF 和 DAE 网格。静态场景 URDF 在机背增加了贴合外壳的
圆角鞍座、中央支柱、顶法兰与紧固件细节，造型和浅色配色参考 LeggedManip_Lab 的
Go2-Piper 资产，不再单独生成宽大的方盒安装板。Piper 底座固定在世界坐标
Z = 0.44 m，平台顶面在非随机实验中也为 0.44 m；抓取程序仍以机械臂 `base_link`
为零点，因此不会把狗背高度
重复加到 MoveIt 目标上。当前 Go2 采用静态 Gazebo 模式和固定站立关节姿态，适合
外观、占位、碰撞与高度对比，但不包含步态、平衡控制和机身晃动。若要研究动态行走
时的抓取误差，需要后续接入完整 Go2 控制器、机身位姿反馈和在线目标更新。

MoveIt 仍以 Piper 的 `base_link` 为规划坐标系，并加入 Go2 机身、安装座、取件平台及
侧边接收平台的保守碰撞体。机械臂抬高 0.44 m 只改变世界坐标变换，不会突破 Piper 的真实关节限位；
配置同时修正了关节限位键名，并延长 KDL 逆解搜索时间。使用
`randomize_bag_pose:=true random_seed:=-1` 可在平台安全范围内随机生成袋子的 X、Y、
偏航角，并用同一个种子随机生成 0.32--0.56 m 的平台顶面高度。平台中心统一为
X=0.60 m，默认袋子 X=0.47 m。终端会打印实际种子，改用该种子即可完整复现实验。
Go2 启动文件中的 `randomize_platform_height` 默认跟随 `randomize_bag_pose`，因此无需
额外参数；若只想随机其中一项，也可以显式设置该参数。
每次抓取节点启动后会先规划到 MoveIt 的 `zero` 命名姿态，六个机械臂关节确认回零后
才进入预抓取；若回零失败，本轮会直接终止，避免从上一次实验的末端姿态继续执行。
Go2 左侧新增一个橙色接收平台，其中心世界坐标仍为 (0.20, 0.50)，顶面高度为 0.30 m；
默认放置中心回到接收平台几何中心 (0.20, 0.50)。由于原抓取四元数在该位置无可用 IK，
携物过程使用经 FK/IK 验证的 joint5 主导预设姿态；joint6 仍保持在约 1.57 rad，
Gazebo 稳定抓取约束负责在腕部重定向期间保持袋体相对位姿。
抓取成功后，机械臂会一次性垂直抬升 0.20 m，使袋底达到 `base_link` 的 Z=0.20 m；
该笛卡尔轨迹单独采用 `lift_velocity_scaling_factor=0.10` 和
`lift_acceleration_scaling_factor=0.01`，通过显式轨迹重定时降低上提冲击。
安全净空；随后以抓取瞬间的 TCP 四元数生成直线笛卡尔运输轨迹，确保侧移全过程不改变
夹爪的世界坐标系朝向。原预设关节目标虽然保持了 `joint6`，却使 TCP 偏航约 1.19 rad，
现仅保留为隔离测试备用。夹爪力控仍以 50 Hz 持续施加抓取力。为减小侧移初段的惯性载荷，
携物阶段单独采用略提高后的 `carry_velocity_scaling_factor=0.04` 和
`carry_acceleration_scaling_factor=0.004`；到达释放位后固定约束继续保持 1 秒，
待 joint5 残余速度衰减后再解锁，避免袋体带着角速度滑离平台中心。额外的 joint5 上提弧度已通过
`post_lift_joint5_raise_angle=0.0 rad` 完全关闭，避免滑轨在垂直上提后继续挤压袋体。
提手中央采用扁平防转抓取段，
通过上下平面接触抵抗袋体绕提手轴的摆转；该接触面还显式设置 ODE 扭转摩擦和
6 mm 接触斑半径，避免只有平移 `mu` 时袋体在点接触上自转。
夹爪以 8 N/指闭合并保持 2 秒后，本地 `stable_grasp_plugin` 会在上提前建立固定关节；
只有袋体距腕部小于 0.30 m 时才允许锁定，避免锁住已滑落的袋子。到达释放位后先解除
固定，再撤去夹爪力并张爪。该约束覆盖 Gazebo 难以稳定求解的悬挂上提和运输阶段。
松爪后读取实际 TCP 姿态，将夹爪局部负 Z 轴投影到世界 XY 平面，沿此前后方向
水平后退 0.03 m，确认与袋把分离后再回到 `zero`，不再从释放位直接规划归零。
运输模式由配置文件的 `use_preset_place_joints` 控制，默认关闭预设关节侧转。
默认在平台中心上方约 0.02 m 松爪，减小自由落体造成的滑移，
分段下降与撤离会等待关节状态更新；若 MoveIt 因控制器末端容差造成起点不同步，
会刷新当前状态并仅重试该段一次，避免扩大全局轨迹起点容差。
让软袋完成最后一小段自由落体；这是当前侧向姿态在线验证过的最低可靠释放高度。
只有最终回零成功后抓取节点才会退出，因此下一轮
重建随机取件平台时，机械臂和袋子都已离开其生成区域。
每次启动会依次重建平台和袋子；平台支柱随高度变化但底部始终贴地，同时 MoveIt 中的
袋子目标高度与平台碰撞体高度也会同步更新，因此可以在不重启 Gazebo 的情况下连续试验。
