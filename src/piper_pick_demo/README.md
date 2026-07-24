# Piper takeaway-bag handle pick on a Go2 platform

This task replaces the cube target with a simulated takeaway bag. The bag body
is 25 x 15 x 10 cm, the total model mass is 300 g, and a segmented arch handle
provides a horizontal grasp surface. Both the body and handle use an ODE
friction coefficient of 0.8.

The Go2 scene uses Unitree's official Go2 URDF and DAE meshes under Piper,
plus a 0.44 m pickup platform under the bag. Piper's mounting plate and the
pickup surface have the same world height, so the original base-relative
grasp pose remains directly comparable with the ground-mounted baseline.

## Scene and model assumptions

- Bag dimensions use the SDF x/y/z axes as length/depth/height.
- The bag model origin is the centre of its bottom face.
- To approximate a flexible paper/plastic bag, its rigid collision core is
  inset to 21 x 11 x 7 cm while the visible size and 300 g inertia remain
  unchanged. The compliant upper 3 cm avoids unrealistic gripper-rail
  interference and the lower core still provides ground contact.
- The handle is 11 cm wide, 6 cm high and 12 mm in diameter.
- The bag is rotated pi/2 around world Z, so the handle spans world Y.
- A task-specific named pregrasp rotates joint6 by pi/2. The TCP then probes
  2 cm horizontally from rear to front, closes vertically across the handle
  with 4 N per finger, and lifts 3 cm. The TCP passes 4 cm beyond the handle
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
  pose (`hip=0`, `thigh=0.8 rad`, `calf=-1.6 rad`) and enables static mode.
  The added Piper mounting surface remains at world Z = 0.44 m.
- Static mode preserves the official articulated appearance and collision
  layout for scene-clearance checks, but it does not simulate Go2 gait,
  suspension, balance control or body disturbance.
- The pickup-platform top is also at world Z = 0.44 m. Its centre is at
  (0.45, 0.0), while the bag remains at (0.32, 0.0) relative to `base_link`.

## Run the Go2-platform comparison

Build and source the ROS 2 workspace. Then use three terminals.

Terminal 1 starts Gazebo, the official static Go2 model, its mounted Piper arm
and the pickup platform:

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

To reset only the elevated bag between trials:

```bash
ros2 run piper_pick_demo reset_takeaway_bag.sh 0.32 0.00 0.44 1.57079632679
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

The launch arguments `bag_x`, `bag_y`, `bag_ground_z`, and `bag_yaw` can
relocate and rotate the bag in Piper's `base_link`. The additional
`support_surface_world_z` argument affects only Gazebo spawning:

```text
bag_world_z = support_surface_world_z + bag_ground_z
```

This separation avoids applying the 0.44 m Go2 mounting height twice. Motion,
force, dimensions and optional MoveIt attachment parameters are in
`config/takeaway_bag_pick.yaml`.

## 中文说明

Go2 场景使用宇树官方 Go2 URDF 和 DAE 网格。Piper 底座和外卖袋支撑面都设置在
世界坐标 Z = 0.44 m；抓取程序仍以机械臂 `base_link` 为零点，因此不会把狗背高度
重复加到 MoveIt 目标上。当前 Go2 采用静态 Gazebo 模式和固定站立关节姿态，适合
外观、占位、碰撞与高度对比，但不包含步态、平衡控制和机身晃动。若要研究动态行走
时的抓取误差，需要后续接入完整 Go2 控制器、机身位姿反馈和在线目标更新。
