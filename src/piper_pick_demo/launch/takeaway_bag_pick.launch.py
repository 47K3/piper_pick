import math
import os
import random
import secrets
import tempfile
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PLATFORM_TOP_THICKNESS = 0.04


def _finite_float(context, argument_name):
    value = float(LaunchConfiguration(argument_name).perform(context))
    if not math.isfinite(value):
        raise ValueError(f"{argument_name} must be a finite number")
    return value


def _boolean(context, argument_name):
    value = LaunchConfiguration(argument_name).perform(context).lower()
    if value in {"true", "1", "yes", "on"}:
        return True
    if value in {"false", "0", "no", "off"}:
        return False
    raise ValueError(f"{argument_name} must be true or false")


def _integer(context, argument_name):
    value = LaunchConfiguration(argument_name).perform(context)
    try:
        return int(value)
    except ValueError as error:
        raise ValueError(f"{argument_name} must be an integer") from error


def _lift_target_base_z(
    target_bag_ground_world_z,
    initial_bag_ground_world_z,
    piper_base_world_z,
):
    if (
        target_bag_ground_world_z + 1.0e-6
        < initial_bag_ground_world_z
    ):
        raise ValueError(
            "lift_target_bag_ground_world_z must not be below the initial "
            f"bag-bottom world Z ({initial_bag_ground_world_z:.4f} m)"
        )
    return target_bag_ground_world_z - piper_base_world_z


def _sample_scene(
    fixed_pose,
    fixed_platform_surface_world_z,
    randomize_bag_pose,
    randomize_platform_height,
    random_seed,
    x_bounds,
    y_bounds,
    yaw_bounds,
    platform_height_bounds,
):
    if not randomize_bag_pose and not randomize_platform_height:
        return (*fixed_pose, fixed_platform_surface_world_z, None)

    randomized_bounds = []
    if randomize_bag_pose:
        randomized_bounds.extend([
            ("bag_x", x_bounds),
            ("bag_y", y_bounds),
            ("bag_yaw", yaw_bounds),
        ])
    if randomize_platform_height:
        randomized_bounds.append(
            ("platform_surface_world_z", platform_height_bounds)
        )

    for name, bounds in randomized_bounds:
        if not all(math.isfinite(value) for value in bounds):
            raise ValueError(f"random {name} bounds must be finite")
        if bounds[0] > bounds[1]:
            raise ValueError(
                f"random {name} minimum must not exceed its maximum"
            )

    effective_seed = (
        secrets.randbits(32)
        if random_seed < 0
        else random_seed
    )
    generator = random.Random(effective_seed)

    bag_x, bag_y, bag_yaw = fixed_pose
    if randomize_bag_pose:
        bag_x = generator.uniform(*x_bounds)
        bag_y = generator.uniform(*y_bounds)
        bag_yaw = generator.uniform(*yaw_bounds)

    platform_surface_world_z = fixed_platform_surface_world_z
    if randomize_platform_height:
        platform_surface_world_z = generator.uniform(
            *platform_height_bounds
        )

    return (
        bag_x,
        bag_y,
        bag_yaw,
        platform_surface_world_z,
        effective_seed,
    )


def _set_pose_z(element, z):
    pose = element.find("pose")
    values = pose.text.split()
    values[2] = f"{z:.9f}"
    pose.text = " ".join(values)


def _set_box_height(element, height):
    size = element.find("./geometry/box/size")
    values = size.text.split()
    values[2] = f"{height:.9f}"
    size.text = " ".join(values)


def _platform_model_xml(model_path, surface_world_z):
    pedestal_height = surface_world_z - PLATFORM_TOP_THICKNESS
    if pedestal_height <= 0.0:
        raise ValueError(
            "platform surface height must exceed its 0.04 m top thickness"
        )

    root = ElementTree.parse(model_path).getroot()
    model = root.find("model")
    for element_name in ("pedestal_visual", "pedestal_collision"):
        element = model.find(f"./link/*[@name='{element_name}']")
        _set_pose_z(element, pedestal_height / 2.0)
        _set_box_height(element, pedestal_height)

    top_centre_z = surface_world_z - PLATFORM_TOP_THICKNESS / 2.0
    for element_name in ("top_visual", "top_collision"):
        element = model.find(f"./link/*[@name='{element_name}']")
        _set_pose_z(element, top_centre_z)

    return ElementTree.tostring(root, encoding="unicode")


def _write_platform_model(model_path, surface_world_z):
    platform_xml = _platform_model_xml(model_path, surface_world_z)
    with tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        prefix="piper_pick_platform_",
        suffix=".sdf",
        delete=False,
    ) as generated_model:
        generated_model.write(platform_xml)
        return generated_model.name


def _remove_generated_model(_context, model_path):
    try:
        os.unlink(model_path)
    except FileNotFoundError:
        pass
    return []


def _launch_setup(
    context,
    bag_model_path,
    platform_model_path,
    config_path,
):
    fixed_bag_x = _finite_float(context, "bag_x")
    fixed_bag_y = _finite_float(context, "bag_y")
    bag_ground_z = _finite_float(context, "bag_ground_z")
    fixed_bag_yaw = _finite_float(context, "bag_yaw")
    support_surface_world_z = _finite_float(
        context,
        "support_surface_world_z",
    )
    piper_base_world_z = _finite_float(context, "piper_base_world_z")
    lift_target_bag_ground_world_z = _finite_float(
        context,
        "lift_target_bag_ground_world_z",
    )
    platform_x = _finite_float(context, "platform_x")
    platform_y = _finite_float(context, "platform_y")
    manage_pickup_platform = _boolean(context, "manage_pickup_platform")
    robust_scene_setup = _boolean(context, "robust_scene_setup")
    randomize_bag_pose = _boolean(context, "randomize_bag_pose")
    randomize_platform_height = _boolean(
        context,
        "randomize_platform_height",
    )
    return_to_zero_before_pick = _boolean(
        context,
        "return_to_zero_before_pick",
    )
    move_to_named_pregrasp = _boolean(
        context,
        "move_to_named_pregrasp",
    )
    use_perception_pose = _boolean(context, "use_perception_pose")
    perception_pose_semantics = LaunchConfiguration(
        "perception_pose_semantics"
    ).perform(context).strip()
    bag_pose_topic = LaunchConfiguration(
        "bag_pose_topic"
    ).perform(context).strip()
    bag_pose_frame = LaunchConfiguration(
        "bag_pose_frame"
    ).perform(context).strip()
    bag_pose_timeout = _finite_float(context, "bag_pose_timeout")
    bag_pose_max_age = _finite_float(context, "bag_pose_max_age")
    perception_lift_height = _finite_float(
        context, "perception_lift_height"
    )
    perception_use_configured_lift_target = _boolean(
        context, "perception_use_configured_lift_target"
    )
    zero_named_target = LaunchConfiguration(
        "zero_named_target"
    ).perform(context).strip()
    place_after_pick = _boolean(context, "place_after_pick")
    return_to_zero_after_pick = _boolean(
        context,
        "return_to_zero_after_pick",
    )
    if (
        return_to_zero_before_pick or return_to_zero_after_pick
    ) and not zero_named_target:
        raise ValueError(
            "zero_named_target must not be empty when homing is enabled"
        )
    place_x = _finite_float(context, "place_x")
    place_y = _finite_float(context, "place_y")
    place_surface_world_z = _finite_float(
        context,
        "place_surface_world_z",
    )
    transport_min_bag_ground_z = _finite_float(
        context,
        "transport_min_bag_ground_z",
    )
    place_descent_steps = _integer(context, "place_descent_steps")
    place_release_clearance = _finite_float(
        context,
        "place_release_clearance",
    )
    place_retreat_distance = _finite_float(
        context,
        "place_retreat_distance",
    )
    place_retreat_steps = _integer(context, "place_retreat_steps")
    if place_descent_steps <= 0 or place_retreat_steps <= 0:
        raise ValueError(
            "place_descent_steps and place_retreat_steps must be positive"
        )
    if place_release_clearance < 0.0:
        raise ValueError("place_release_clearance must not be negative")
    if place_retreat_distance <= 0.0:
        raise ValueError("place_retreat_distance must be positive")
    random_seed = _integer(context, "random_seed")

    (
        bag_x,
        bag_y,
        bag_yaw,
        platform_surface_world_z,
        effective_seed,
    ) = _sample_scene(
        fixed_pose=(fixed_bag_x, fixed_bag_y, fixed_bag_yaw),
        fixed_platform_surface_world_z=support_surface_world_z,
        randomize_bag_pose=randomize_bag_pose,
        randomize_platform_height=randomize_platform_height,
        random_seed=random_seed,
        x_bounds=(
            _finite_float(context, "random_bag_x_min"),
            _finite_float(context, "random_bag_x_max"),
        ),
        y_bounds=(
            _finite_float(context, "random_bag_y_min"),
            _finite_float(context, "random_bag_y_max"),
        ),
        yaw_bounds=(
            _finite_float(context, "random_bag_yaw_min"),
            _finite_float(context, "random_bag_yaw_max"),
        ),
        platform_height_bounds=(
            _finite_float(context, "random_platform_height_min"),
            _finite_float(context, "random_platform_height_max"),
        ),
    )
    bag_world_z = platform_surface_world_z + bag_ground_z
    bag_base_ground_z = (
        platform_surface_world_z - piper_base_world_z + bag_ground_z
    )
    lift_target_bag_ground_z = _lift_target_base_z(
        lift_target_bag_ground_world_z,
        bag_world_z,
        piper_base_world_z,
    )
    platform_base_z = platform_surface_world_z - piper_base_world_z
    platform_collision_z = (
        platform_base_z - PLATFORM_TOP_THICKNESS / 2.0
    )
    place_ground_z = place_surface_world_z - piper_base_world_z
    drop_platform_collision_z = (
        place_ground_z - PLATFORM_TOP_THICKNESS / 2.0
    )

    if randomize_bag_pose or randomize_platform_height:
        pose_message = (
            "Randomized takeaway-pick scene: "
            f"seed={effective_seed}, "
            f"base_link=(x={bag_x:.4f}, y={bag_y:.4f}, "
            f"ground_z={bag_base_ground_z:.4f}, yaw={bag_yaw:.4f}), "
            f"bag_world_z={bag_world_z:.4f}, "
            f"platform_top_world_z={platform_surface_world_z:.4f}, "
            f"lift_target_bag_world_z="
            f"{lift_target_bag_ground_world_z:.4f}"
        )
    else:
        pose_message = (
            "Fixed takeaway-pick scene: "
            f"base_link=(x={bag_x:.4f}, y={bag_y:.4f}, "
            f"ground_z={bag_base_ground_z:.4f}, yaw={bag_yaw:.4f}), "
            f"bag_world_z={bag_world_z:.4f}, "
            f"platform_top_world_z={platform_surface_world_z:.4f}, "
            f"lift_target_bag_world_z="
            f"{lift_target_bag_ground_world_z:.4f}"
        )

    spawn_bag = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "takeaway_bag",
            "-file", bag_model_path,
            "-x", str(bag_x),
            "-y", str(bag_y),
            "-z", str(bag_world_z),
            "-Y", str(bag_yaw),
        ],
        output="screen",
    )

    # Make repeated randomized trials possible without restarting Gazebo.
    # DeleteEntity returns normally even when the previous bag is absent.
    delete_previous_bag = ExecuteProcess(
        cmd=[
            "ros2",
            "service",
            "call",
            "/delete_entity",
            "gazebo_msgs/srv/DeleteEntity",
            "{name: 'takeaway_bag'}",
        ],
        output="screen",
    )

    pick_bag = Node(
        package="piper_pick_demo",
        executable="pick_by_xyz",
        name="pick_takeaway_bag",
        parameters=[
            config_path,
            {
                "bag_x": bag_x,
                "bag_y": bag_y,
                "bag_ground_z": bag_base_ground_z,
                "lift_target_bag_ground_z": lift_target_bag_ground_z,
                "bag_yaw": bag_yaw,
                "platform_x": platform_x,
                "platform_y": platform_y,
                "platform_z": platform_collision_z,
                "return_to_zero_before_pick": return_to_zero_before_pick,
                "move_to_named_pregrasp": move_to_named_pregrasp,
                "zero_named_target": zero_named_target,
                "use_perception_pose": use_perception_pose,
                "perception_pose_semantics": perception_pose_semantics,
                "bag_pose_topic": bag_pose_topic,
                "bag_pose_frame": bag_pose_frame,
                "bag_pose_timeout": bag_pose_timeout,
                "bag_pose_max_age": bag_pose_max_age,
                "perception_lift_height": perception_lift_height,
                "perception_use_configured_lift_target": (
                    perception_use_configured_lift_target
                ),
                "place_after_pick": place_after_pick,
                "return_to_zero_after_pick": return_to_zero_after_pick,
                "place_x": place_x,
                "place_y": place_y,
                "place_ground_z": place_ground_z,
                "transport_min_bag_ground_z": transport_min_bag_ground_z,
                "place_descent_steps": place_descent_steps,
                "place_release_clearance": place_release_clearance,
                "place_retreat_distance": place_retreat_distance,
                "place_retreat_steps": place_retreat_steps,
                "drop_platform_x": place_x,
                "drop_platform_y": place_y,
                "drop_platform_z": drop_platform_collision_z,
            },
        ],
        output="screen",
    )

    if robust_scene_setup:
        if not manage_pickup_platform:
            raise ValueError(
                "robust_scene_setup requires manage_pickup_platform=true"
            )
        generated_platform_path = _write_platform_model(
            platform_model_path,
            platform_surface_world_z,
        )
        scene_manager = Node(
            package="piper_pick_demo",
            executable="sim_random_scene_manager.py",
            name="sim_random_scene_manager",
            parameters=[{
                "bag_model_path": bag_model_path,
                "platform_model_path": generated_platform_path,
                "bag_pose": [bag_x, bag_y, bag_world_z, bag_yaw],
                "platform_pose": [platform_x, platform_y, 0.0, 0.0],
                "ready_service": "/piper_wide_scene/ready",
                "status_topic": "/piper_wide_scene/status",
                "service_timeout_seconds": 12.0,
                "retry_delay_seconds": 1.0,
                "poll_interval_seconds": 0.20,
                "model_states_max_age_seconds": 1.0,
                "delete_absence_samples": 5,
                "delete_quiet_seconds": 1.0,
                "platform_settle_seconds": 0.75,
                "pose_stable_samples": 5,
                "bag_settle_timeout_seconds": 10.0,
                "bag_spawn_clearance": 0.03,
                "platform_pose_tolerance": 0.005,
                "bag_xy_tolerance": 0.025,
                "bag_ground_z_tolerance": 0.015,
                "bag_yaw_tolerance": 0.20,
                "linear_velocity_tolerance": 0.02,
                "angular_velocity_tolerance": 0.10,
                "arm_park_timeout_seconds": 90.0,
                "arm_parked_service": "/piper_wide_scene/arm_parked",
                "max_attempts": 3,
            }],
            output="screen",
        )
        remove_platform_file_on_exit = RegisterEventHandler(
            OnProcessExit(
                target_action=scene_manager,
                on_exit=[
                    OpaqueFunction(
                        function=_remove_generated_model,
                        kwargs={"model_path": generated_platform_path},
                    )
                ],
            )
        )
        return [
            LogInfo(msg=pose_message),
            remove_platform_file_on_exit,
            scene_manager,
            TimerAction(period=2.0, actions=[pick_bag]),
        ]

    start_pick_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_bag,
            on_exit=[TimerAction(period=2.0, actions=[pick_bag])],
        )
    )

    spawn_after_delete = RegisterEventHandler(
        OnProcessExit(
            target_action=delete_previous_bag,
            on_exit=[TimerAction(period=0.25, actions=[spawn_bag])],
        )
    )

    actions = [
        LogInfo(msg=pose_message),
        spawn_after_delete,
        start_pick_after_spawn,
    ]
    if manage_pickup_platform:
        generated_platform_path = _write_platform_model(
            platform_model_path,
            platform_surface_world_z,
        )
        spawn_platform = Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            arguments=[
                "-entity", "takeaway_pickup_platform",
                "-file", generated_platform_path,
                "-x", str(platform_x),
                "-y", str(platform_y),
                "-z", "0.0",
            ],
            output="screen",
        )
        delete_previous_platform = ExecuteProcess(
            cmd=[
                "ros2",
                "service",
                "call",
                "/delete_entity",
                "gazebo_msgs/srv/DeleteEntity",
                "{name: 'takeaway_pickup_platform'}",
            ],
            output="screen",
        )
        delete_bag_after_platform_spawn = RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_platform,
                on_exit=[
                    OpaqueFunction(
                        function=_remove_generated_model,
                        kwargs={"model_path": generated_platform_path},
                    ),
                    TimerAction(
                        period=0.25,
                        actions=[delete_previous_bag],
                    ),
                ],
            )
        )
        spawn_platform_after_delete = RegisterEventHandler(
            OnProcessExit(
                target_action=delete_previous_platform,
                on_exit=[
                    TimerAction(period=0.25, actions=[spawn_platform])
                ],
            )
        )
        actions.extend([
            delete_bag_after_platform_spawn,
            spawn_platform_after_delete,
            delete_previous_platform,
        ])
    else:
        actions.append(delete_previous_bag)

    return actions


def generate_launch_description():
    package_share = get_package_share_directory("piper_pick_demo")
    bag_model_path = os.path.join(
        package_share,
        "models",
        "takeaway_bag_20x10x10.sdf",
    )
    platform_model_path = os.path.join(
        package_share,
        "models",
        "pickup_platform.sdf",
    )
    config_path = os.path.join(
        package_share, "config", "takeaway_bag_pick.yaml"
    )

    return LaunchDescription([
        DeclareLaunchArgument("bag_x", default_value="0.47"),
        DeclareLaunchArgument("bag_y", default_value="0.00"),
        DeclareLaunchArgument("bag_ground_z", default_value="0.00"),
        DeclareLaunchArgument("bag_yaw", default_value="1.57079632679"),
        DeclareLaunchArgument(
            "randomize_bag_pose",
            default_value="false",
            description=(
                "Sample bag x/y/yaw with random_seed instead of using the "
                "fixed bag values."
            ),
        ),
        DeclareLaunchArgument(
            "randomize_platform_height",
            default_value="false",
            description=(
                "Sample the platform-top height using random_seed. This is "
                "independent of bag randomization but shares its generator."
            ),
        ),
        DeclareLaunchArgument(
            "return_to_zero_before_pick",
            default_value="false",
            description=(
                "Move the arm to zero_named_target before starting each "
                "pick sequence."
            ),
        ),
        DeclareLaunchArgument(
            "move_to_named_pregrasp",
            default_value="true",
            description=(
                "Move through the fixed named pregrasp before planning the "
                "visual target approach. Disable to plan from the current "
                "observation pose, matching the real pipeline."
            ),
        ),
        DeclareLaunchArgument(
            "robust_scene_setup",
            default_value="false",
            description=(
                "Replace randomized Gazebo entities through the retrying "
                "scene manager and expose a scene-readiness barrier."
            ),
        ),
        DeclareLaunchArgument(
            "use_perception_pose",
            default_value="false",
            description=(
                "Use the stable camera-derived pose instead of launch-time "
                "bag coordinates for MoveIt target generation."
            ),
        ),
        DeclareLaunchArgument(
            "perception_pose_semantics",
            default_value="handle_center",
        ),
        DeclareLaunchArgument(
            "bag_pose_topic",
            default_value="/takeaway_perception/handle_pose_base",
        ),
        DeclareLaunchArgument("bag_pose_frame", default_value="base_link"),
        DeclareLaunchArgument("bag_pose_timeout", default_value="15.0"),
        DeclareLaunchArgument("bag_pose_max_age", default_value="1.0"),
        DeclareLaunchArgument(
            "perception_lift_height", default_value="0.12"
        ),
        DeclareLaunchArgument(
            "perception_use_configured_lift_target",
            default_value="false",
            description=(
                "Keep the launch-computed fixed-world lift target after "
                "visual localization instead of adding a relative lift."
            ),
        ),
        DeclareLaunchArgument(
            "zero_named_target",
            default_value="zero",
            description="MoveIt named arm state used for pre-pick homing.",
        ),
        DeclareLaunchArgument(
            "place_after_pick",
            default_value="false",
            description=(
                "Carry the bag to the configured side destination before "
                "releasing it."
            ),
        ),
        DeclareLaunchArgument(
            "return_to_zero_after_pick",
            default_value="false",
            description=(
                "Return to zero_named_target after placing and retreating."
            ),
        ),
        DeclareLaunchArgument("place_x", default_value="0.20"),
        DeclareLaunchArgument("place_y", default_value="0.50"),
        DeclareLaunchArgument(
            "place_surface_world_z",
            default_value="0.30",
            description="World Z of the side receiving surface.",
        ),
        DeclareLaunchArgument(
            "transport_min_bag_ground_z",
            default_value="0.10",
            description=(
                "Minimum bag-bottom Z in base_link during lateral transport."
            ),
        ),
        DeclareLaunchArgument(
            "place_descent_steps",
            default_value="4",
            description="Number of short Cartesian placement descents.",
        ),
        DeclareLaunchArgument(
            "place_release_clearance",
            default_value="0.02",
            description=(
                "Bag-bottom clearance above the side platform at release."
            ),
        ),
        DeclareLaunchArgument(
            "place_retreat_distance",
            default_value="0.03",
            description=(
                "Horizontal front-to-back TCP retreat after releasing "
                "the bag."
            ),
        ),
        DeclareLaunchArgument(
            "place_retreat_steps",
            default_value="3",
            description="Number of short Cartesian retreat moves.",
        ),
        DeclareLaunchArgument(
            "random_seed",
            default_value="42",
            description=(
                "Deterministic random seed; use a negative value for a new "
                "seed on every launch."
            ),
        ),
        DeclareLaunchArgument("random_bag_x_min", default_value="0.475"),
        DeclareLaunchArgument("random_bag_x_max", default_value="0.60"),
        DeclareLaunchArgument("random_bag_y_min", default_value="-0.07"),
        DeclareLaunchArgument("random_bag_y_max", default_value="0.07"),
        DeclareLaunchArgument(
            "random_bag_yaw_min",
            default_value="1.39626340160",
        ),
        DeclareLaunchArgument(
            "random_bag_yaw_max",
            default_value="1.74532925199",
        ),
        DeclareLaunchArgument(
            "support_surface_world_z",
            default_value="0.00",
            description=(
                "Fixed world Z of the platform top when randomization is "
                "disabled."
            ),
        ),
        DeclareLaunchArgument("piper_base_world_z", default_value="0.00"),
        DeclareLaunchArgument(
            "lift_target_bag_ground_world_z",
            default_value="0.56",
            description=(
                "World Z reached by the bag bottom after the dynamic lift."
            ),
        ),
        DeclareLaunchArgument("platform_x", default_value="0.60"),
        DeclareLaunchArgument("platform_y", default_value="0.00"),
        DeclareLaunchArgument(
            "manage_pickup_platform",
            default_value="false",
            description=(
                "Delete and respawn the pickup platform at the selected "
                "height before spawning the bag."
            ),
        ),
        DeclareLaunchArgument(
            "random_platform_height_min",
            default_value="0.32",
            description="Minimum randomized platform-top world Z.",
        ),
        DeclareLaunchArgument(
            "random_platform_height_max",
            default_value="0.56",
            description="Maximum randomized platform-top world Z.",
        ),
        OpaqueFunction(
            function=_launch_setup,
            kwargs={
                "bag_model_path": bag_model_path,
                "platform_model_path": platform_model_path,
                "config_path": config_path,
            },
        ),
    ])
