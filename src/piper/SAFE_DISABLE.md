# PiPER guarded one-command disable

The normal real-system shutdown is now one command:

```bash
ros2 launch piper safe_disable.launch.py \
  confirmation:=DISABLE_REAL_PIPER
```

The confirmation token prevents an accidental launch from disabling physical
motors. The default command topic is `/joint_commands`, matching
`pick_cube_real/real_system.launch.py`. The launch defaults to
`ROS_DOMAIN_ID=42`. If no `piper_single_ctrl` process exists, it starts a
temporary driver on `can0` with `auto_enable=false`; the launch shuts that
driver down after the disable process finishes. If a driver already exists,
it is reused and a second CAN driver is never started.

The physical USB-CAN adapter must still exist in Linux. If `can0` is absent,
reconnect the adapter and activate it before running the disable command:

```bash
bash /home/zyw/piper_pick_ws/can_activate.sh can0 1000000
```

## Automatic sequence

The command performs the former manual steps in order:

1. Wait for fresh joint feedback, normal `/arm_status`, and `/enable_srv`.
2. Lock `/piper_real_trajectory_bridge` and ask it to yield its command
   publisher. An active trajectory or gripper hold makes this step fail.
3. Reject the operation if another command publisher remains.
4. Require the current J2/J3/J5 feedback to be in the low-risk entry envelope.
5. Move slowly to J2=0.10, J3=-0.10 and J5=0.35 rad while preserving the
   other arm joints and gripper position.
6. Require the parking pose to remain within tolerance for one second.
7. Call `/enable_srv` with `enable_request: false`, print `DISABLED`, and exit.

Any failed gate exits nonzero without sending the motor-disable request. Keep
clear throughout the sequence and keep the physical E-stop accessible.
Disabling torque can still let an unsupported arm settle under gravity.

The accepted entry envelope is:

```text
0.0 <= J2 < 0.1745 rad
-0.1745 < J3 <= 0.0 rad
0.2094 < J5 < 0.7854 rad
```

Measured feedback may use at most 0.005 rad boundary tolerance for encoder
noise; commanded parking targets remain strictly inside the envelope.

## Shell setup

If the terminal has not already sourced the workspace:

```bash
export ROS_DOMAIN_ID=42
export ROS2CLI_NO_DAEMON=1
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
```

Do not stop the PiPER driver or CAN interface until the command reports:

```text
DISABLED: Driver reports disable succeeded.
```

The legacy `prepare`, `confirm`, and `cancel` services remain available when
the executable is started manually with `auto_start:=false`; they are not
needed for the normal launch command above.
