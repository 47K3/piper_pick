# Piper takeaway-bag handle pick

This task replaces the cube target with a simulated takeaway bag. The bag body
is 25 x 15 x 10 cm, the total model mass is 300 g, and a segmented arch handle
provides a horizontal grasp surface. Both the body and handle use an ODE
friction coefficient of 0.8.

## Model assumptions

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

## Run

Build and source the ROS 2 workspace, then start the Piper Gazebo simulation and
MoveIt in separate terminals:

```bash
ros2 launch piper_gazebo piper_gazebo.launch.py
ros2 launch piper_with_gripper_moveit piper_moveit.launch.py
```

With both ready, spawn the bag and run the pick sequence:

```bash
ros2 launch piper_pick_demo takeaway_bag_pick.launch.py
```

To reset only the bag between trials:

```bash
ros2 run piper_pick_demo reset_takeaway_bag.sh 0.32 0.00 0.00 1.57079632679
```

The launch arguments `bag_x`, `bag_y`, `bag_ground_z`, and `bag_yaw` can
relocate and rotate the bag. Keep the model and task coordinates identical.
Motion, force, dimensions and optional MoveIt attachment parameters are in
`config/takeaway_bag_pick.yaml`.
