# PiPER + static Go2 physical pick-and-place reproduction

This is the physical counterpart of the fixed Gazebo takeaway-bag trial.  It
uses real joint feedback as MoveIt's state, a guarded trajectory action bridge,
and the PiPER gripper command path.  It does not start Gazebo or use a virtual
grasp lock.

The files are experimental controls, not a safety-rated robot controller.
Keep the physical emergency stop/power isolation accessible, keep everyone out
of the workspace, and mechanically support the Go2.  A software service or
Ctrl+C is not an emergency stop.  Never remove power from an unsupported arm.

## Files

- `launch/piper_real_system.launch.py`: physical driver, trajectory bridge,
  robot state publisher, MoveIt, and optional RViz.  Driver auto-enable is
  forced off and the bridge starts locked.
- `config/takeaway_bag_pick_real.yaml`: the canonical physical workspace,
  active-observation scan, grasp geometry, and motion profile shared by all
  real takeaway-bag entry points.
- `launch/takeaway_bag_pick_real.launch.py`: stage-gated physical task; it
  contains no Gazebo actions.
- `piper/real_trajectory_bridge.py`: real feedback republisher and guarded
  `FollowJointTrajectory` action servers.

## 1. Build and offline checks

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
colcon test-result --verbose
```

Do not continue if these targeted checks fail.  The optional package-wide
`colcon test --packages-select piper` also checks the unmodified vendor sources
and currently reports their pre-existing flake8/pep257 debt; those historical
style findings are separate from the targeted physical-control checks above.

## 2. Physical checklist

Use two people for the first run: one terminal operator and one observer with
the physical stop.  Before starting ROS, verify all of the following:

1. PiPER is bolted to the real adapter, every fastener is tight, and cable
   motion cannot pull the arm.
2. Go2 cannot walk, sit, roll, or change body height.  Use a rigid support;
   software standing mode is not a fixture.
3. The complete swept volume, the area below the arm, and the suspended-bag
   swing volume are empty.
4. The first trial uses an empty/light replica of the 20 x 10 x 10 cm bag.
5. The pickup and receiving surfaces cannot move.
6. The operator has measured all values below in PiPER `base_link`, not in the
   room/world frame:

```text
bag_x, bag_y, bag_ground_z, bag_yaw
pickup_surface_z
place_x, place_y, place_surface_z
```

The simulation defaults are:

```text
bag       = (0.47, 0.00, 0.00, yaw=pi/2)
pickup z  = 0.00
place     = (0.20, 0.50, -0.14)
```

They are only valid when the physical mount, platforms, and bag reproduce the
simulation geometry.  Measure them again; do not infer them from world height.

### 2.1 Head-lidar pregrasp clearance

The physical configuration applies equal-and-opposite offsets to the
`takeaway_bag_pregrasp` named state:

```text
pregrasp_joint2_offset = -0.10 rad
pregrasp_joint5_offset = +0.10 rad
```

The resulting target is `joint2=1.388584 rad`, `joint5=-1.076445 rad`.
Joint5 therefore retains about 0.144 rad of margin from its -1.22 rad hardware
limit while the calibrated TCP orientation is preserved. With the current URDF
FK, `tcp_link` moves about 5.9 mm toward `base_link -X` and 11.1 mm upward from
the original named state to improve clearance from the Go2 head lidar.

Each offset is limited to 0.20 rad and their sum must remain within 0.02 rad.
Inspect the complete planned path in RViz with an observer on the physical stop
before execution. These endpoint offsets do not replace modelling the measured
lidar pose and geometry in MoveIt's planning scene.

### 2.2 Head lidar and wrist D435 frames

The Go2 lidar still follows the `unitree_go2w_agent_sdk/unitree_ros2` frame
convention.  The Gazebo-only Piper model now follows the camera-plugin route
from Agilex-College and contains a rendered D435 plus a ROS 2 depth sensor.

The Go2 description publishes `base_link -> radar_link` at
`xyz="0.28945 0 -0.046825" rpy="0 2.8782 0"`; `radar_link` is an empty frame.
The Gazebo Piper description uses the measured `link6 -> camera_link` at
`xyz="-0.095132495458 0.012920259279 0.054793960284"` and
`rpy="-0.097436792138 -1.155455839233 0.130269924544"`.  Its 90 x 25 x 25 mm
body, padded collision, 72 g approximate inertia, and
`libgazebo_ros_camera.so` sensor exist only in the Gazebo xacro.  The hardware
MoveIt model continues to receive its padded D435 through PlanningScene.

On hardware, follow the reference `description.launch.py` pattern: publish the
hand-eye-calibrated static transform from `link6` to the RealSense
`camera_link`, while the driver publishes its calibrated optical children.
Use measured PlanningScene objects for MoveIt clearance instead of changing
the reference URDF dynamics or frame hierarchy.

## 3. Start the locked real system

First verify that no old Piper driver is running:

```bash
pgrep -af 'piper_single_ctrl|start_single_piper.launch.py'
```

If this prints any driver/launch process, return to the terminal that started
it, press `Ctrl+C`, and repeat the check until it prints nothing.  The real
system launch also performs this check and aborts before opening CAN if it finds
an existing `piper_single_ctrl` process.  Never run two drivers against `can0`.

In terminal 1:

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/tmp/piper_real_logs

ros2 launch piper_pick_demo piper_real_system.launch.py \
  can_port:=can0 use_rviz:=true
```

Expected warning:

```text
Physical trajectory bridge started LOCKED
```

This launch does not use `mock_components/GenericSystem`.  The driver command
input is `/joint_commands`; real feedback is republished as `/joint_states` for
MoveIt and `robot_state_publisher`.

In terminal 2, source the same environment and verify:

```bash
ros2 topic echo /arm_status --once
ros2 topic echo /joint_states_feedback --once
ros2 topic echo /joint_states --once
ros2 topic echo /piper_real_trajectory_bridge/status --once
ros2 topic info /joint_commands -v
```

Required conditions:

- `arm_status: 0`, `err_code: 0`, and no unexpected motion;
- `/joint_states` matches `/joint_states_feedback` (the gripper is divided by
  `gripper_val_mutiple=2` for MoveIt's half-stroke model);
- `/joint_commands` has exactly one publisher (the bridge) and the vendor
  driver is its subscriber;
- the bridge reports `LOCKED_STARTUP`;
- RViz robot pose matches the physical pose.

If any condition fails, stop here.  Stopping the launch does not necessarily
disable motors that were already enabled.

## 4. Test the stop and a small motion before the task

With the arm empty, Go2 supported, and the observer ready, enable the vendor
driver explicitly:

```bash
ros2 service call /enable_srv piper_msgs/srv/Enable \
  "{enable_request: true}"
```

The response must be `enable_response: true`.  This enables the driver but
does not by itself create a trajectory.

Arm the trajectory bridge:

```bash
ros2 service call \
  /piper_real_trajectory_bridge/set_execution_enabled \
  std_srvs/srv/SetBool "{data: true}"
```

The response must say `Trajectory execution armed`.  In RViz:

1. Set arm velocity and acceleration scaling to 1%.
2. Plan a target no more than one degree from the current pose.
3. Inspect the complete plan and execute it once.
4. Lock the bridge and confirm the motion stops at the current pose:

```bash
ros2 service call \
  /piper_real_trajectory_bridge/set_execution_enabled \
  std_srvs/srv/SetBool "{data: false}"
```

Repeat the explicit arm service only if the driver was disabled, then arm the
bridge again before running a task.  Do not proceed unless the small-motion
test follows the correct direction without a start-state jump.

## 5. First grasp: lift 5 cm, return, release, retreat, safe-park

The first stage deliberately does not carry the bag sideways.  It grasps,
lifts 5 cm, holds for three seconds, lowers to the original grasp height,
releases, retreats, and moves to the `safe_park` named state.

Replace every coordinate below with the measured value:

```bash
ros2 launch piper_pick_demo takeaway_bag_pick_real.launch.py \
  stage:=pick_lift_return \
  confirmation:=MOVE_REAL_PIPER_PICK_TEST \
  bag_x:=0.47 bag_y:=0.00 bag_ground_z:=0.00 \
  bag_yaw:=1.57079632679 pickup_surface_z:=0.00 \
  lift_height:=0.05 gripper_force:=1.0
```

Pass criteria:

- the rear approach and 2 cm insertion align with the handle;
- closure is centred and the handle does not touch a gripper rail;
- the bag remains stable during the 5 cm lift and three-second hold;
- the bag is lowered before release, not dropped from the lifted pose;
- retreat clears the bag and the final state is `safe_park`;
- `arm_status` and `err_code` stay zero.

Run at least ten successful light-bag trials before full transport.  Increase
`gripper_force` only in small increments and never beyond 3.0, which is the
limit enforced by the current PiPER ROS driver/bridge path.

## 6. Full simulation-geometry reproduction

Only after the staged trials pass, use the real 300 g bag and the measured
receiving platform.  The exact simulation carry/release joint presets are used
when `use_preset_place_joints:=true`; this requires the physical mount and
platform geometry to match the simulation.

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

The sequence is:

```text
current state -> takeaway_bag_pregrasp -> horizontal approach
-> real gripper hold -> dynamic world-Z lift -> three-second hold
-> preset high carry -> preset release -> settle -> release
-> 3 cm horizontal front-to-back retreat -> safe_park
```

The bag is attached to MoveIt's planning scene during transport for collision
checking.  The attachment is geometric only; it does not hold the real bag.

After release, the node reads the actual TCP pose, projects the TCP local
negative-Z direction onto the world XY plane, and retracts 3 cm along that
horizontal direction before commanding `safe_park`. Validate this short
front-to-back retreat at low speed on the physical setup before normal use.

Success is the terminal message:

```text
Pick-place-home cycle completed; next trial is safe to start.
```

Do not start another trial until the previous task process exits with code 0
and the physical arm is visibly at `safe_park`.

## 7. Failure while holding the bag

If planning/execution fails after the gripper hold begins, the real backend
leaves the bridge's gripper hold latched instead of automatically dropping the
bag.  The task exits with an error, but the bridge continues sending the hold.

1. Do not stop terminal 1 and do not lock/yield the bridge while the bag is
   unsupported.
2. Install an external support under the bag without entering pinch points.
3. Once the bag is supported, release the latched hold explicitly:

```bash
ros2 service call \
  /piper_real_trajectory_bridge/release_gripper_hold \
  std_srvs/srv/Trigger "{}"
```

This clears the software latch but deliberately does **not** open the physical
gripper.  With the external support still installed, select the MoveIt
`gripper` group and named target `open` in RViz, inspect that one-joint plan,
and execute it.  Then verify the bag is free.

4. Lock the bridge with `set_execution_enabled=false`.
5. Inspect `/piper_real_trajectory_bridge/status` and recover using a new,
   inspected MoveIt plan.  Re-arm only after the cause is understood.

Use the physical emergency stop for dangerous unexpected motion.  Be aware
that emergency stop or power loss can allow the arm or payload to fall.

## 8. Guarded shutdown

Normal shutdown requires the arm to be empty and at `safe_park`.  First lock
the bridge:

```bash
ros2 service call \
  /piper_real_trajectory_bridge/set_execution_enabled \
  std_srvs/srv/SetBool "{data: false}"
```

Yield the bridge's command publisher to the safe-disable node.  This is
one-way; restart the real-system launch before any later experiment.

```bash
ros2 service call \
  /piper_real_trajectory_bridge/yield_command_output \
  std_srvs/srv/Trigger "{}"
```

Start the parking/disable node in terminal 3:

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
ros2 launch piper safe_disable.launch.py \
  command_topic:=/joint_commands gripper_val_mutiple:=2
```

Then:

```bash
ros2 service call /piper_safe_disable_node/prepare \
  std_srvs/srv/Trigger "{}"

ros2 topic echo /piper_safe_disable_node/status --once
```

At `READY`, the motors are still enabled.  Install padded external support,
then and only then confirm:

```bash
ros2 service call /piper_safe_disable_node/confirm \
  std_srvs/srv/SetBool "{data: true}"
```

After successful disable confirmation, stop all ROS launches and power down
according to the hardware procedure.  If `prepare` is rejected, do not bypass
it or call the disable service directly.
