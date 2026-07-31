# PiPER two-stage safe disable

This node reduces the risk of disabling a gravity-loaded PiPER arm. It does
not make an unsupported arm safe and it never disables automatically.

## Safety model

1. `prepare` is accepted only with fresh, normal feedback, no competing joint
   command publisher, and J2/J3/J5 already inside the low-risk folded range.
2. The node slowly commands J2=0.10, J3=-0.10 and J5=0.35 rad by default,
   while preserving J1/J4/J6 and the gripper.
3. At `READY`, the arm remains enabled. Install padded external support while
   keeping people out of pinch points.
4. `confirm` requires `data: true`, which explicitly means the operator has
   installed support. Only then is `/enable_srv` called with `false`.

The entry/parking envelope is:

```text
0.0 <= J2 < 0.1745 rad
-0.1745 < J3 <= 0.0 rad
0.2094 < J5 < 0.7854 rad
```

The range comes from AgileX's published safe-stop example. It reduces falling
energy; it does not guarantee that the arm will not move after motor disable.

## Run

Start the existing PiPER control node first, with the arm enabled and no other
publisher on `/joint_states`. Then start this node in another terminal:

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
ros2 launch piper safe_disable.launch.py
```

Begin parking:

```bash
ros2 service call /piper_safe_disable_node/prepare \
  std_srvs/srv/Trigger "{}"
```

Check the latched status:

```bash
ros2 topic echo /piper_safe_disable_node/status --once
```

When the status is `READY`, the arm is still powered. After padded external
support is physically installed, confirm:

```bash
ros2 service call /piper_safe_disable_node/confirm \
  std_srvs/srv/SetBool "{data: true}"
```

Cancel before confirmation without disabling:

```bash
ros2 service call /piper_safe_disable_node/cancel \
  std_srvs/srv/Trigger "{}"
```

Stopping the node does not disable the arm.
