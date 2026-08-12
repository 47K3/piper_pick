import ast
import math
import re
import runpy
import unittest
from pathlib import Path
from xml.etree import ElementTree

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = PACKAGE_ROOT.parents[1]
GO2_DESCRIPTION_ROOT = REPOSITORY_ROOT / "src/go2_description"
PIPER_DESCRIPTION_ROOT = REPOSITORY_ROOT / "src/piper_description"
MOVEIT_CONFIG_ROOT = (
    REPOSITORY_ROOT
    / "src/piper_moveit/piper_with_gripper_moveit/config"
)
MOUNT_HEIGHT = 0.44
GO2_BASE_HEIGHT = 0.32
PLATFORM_CENTER_X = 0.60
DROP_PLATFORM_X = 0.20
DROP_PLATFORM_Y = 0.50
PLACE_X = 0.20
PLACE_Y = 0.50
DROP_PLATFORM_HEIGHT = 0.30
LIFT_TARGET_BAG_GROUND_WORLD_Z = 0.56
MOUNT_MATERIALS = {
    "mount_graphite",
    "mount_shell",
    "mount_piper_blue",
    "mount_accent",
    "mount_fastener",
}
OFFICIAL_GO2_MESHES = {
    "base.dae",
    "calf.dae",
    "calf_mirror.dae",
    "foot.dae",
    "hip.dae",
    "thigh.dae",
    "thigh_mirror.dae",
}


def _read(relative_path):
    return (PACKAGE_ROOT / relative_path).read_text(encoding="utf-8")


def _model_root(relative_path):
    root = ElementTree.parse(PACKAGE_ROOT / relative_path).getroot()
    return root.find("model")


def _box_top(model, element_type, element_name):
    element = model.find(
        f"./link/{element_type}[@name='{element_name}']"
    )
    assert element is not None

    pose_z = float(element.findtext("pose").split()[2])
    size_z = float(element.findtext("./geometry/box/size").split()[2])
    return pose_z + size_z / 2.0


def _mount_height_constant(relative_path):
    match = re.search(
        r'^MOUNT_SURFACE_WORLD_Z = "([0-9.]+)"$',
        _read(relative_path),
        flags=re.MULTILINE,
    )
    assert match is not None
    return float(match.group(1))


def _remove_formatting_whitespace(element):
    if element.text is not None and not element.text.strip():
        element.text = None
    if element.tail is not None and not element.tail.strip():
        element.tail = None

    for child in element:
        _remove_formatting_whitespace(child)


class Go2SceneAssetTests(unittest.TestCase):
    def test_launch_files_are_valid_python(self):
        launch_files = [
            PACKAGE_ROOT / "launch/takeaway_bag_pick.launch.py",
            PACKAGE_ROOT / "launch/go2_piper_gazebo.launch.py",
            PACKAGE_ROOT / "launch/go2_takeaway_bag_pick.launch.py",
            PACKAGE_ROOT
            / "launch/go2_wide_active_observation_scene.launch.py",
            PACKAGE_ROOT
            / "launch/go2_wide_active_observation_pick.launch.py",
            REPOSITORY_ROOT
            / "src/piper_sim/piper_gazebo/launch/piper_with_gripper"
            / "piper_gazebo.launch.py",
        ]

        for launch_file in launch_files:
            ast.parse(
                launch_file.read_text(encoding="utf-8"),
                filename=str(launch_file),
            )

    def test_wide_active_observation_pick_is_visual_and_reproducible(self):
        launch_source = _read(
            "launch/go2_wide_active_observation_pick.launch.py"
        )
        self.assertIn("'randomize_bag_pose': 'true'", launch_source)
        self.assertIn("'randomize_platform_height': 'true'", launch_source)
        self.assertIn("'use_perception_pose': 'true'", launch_source)
        self.assertIn(
            "'bag_pose_topic': "
            "'/piper_active_observation/target'",
            launch_source,
        )
        self.assertIn(
            "'perception_use_configured_lift_target': 'true'",
            launch_source,
        )
        self.assertIn("'robust_scene_setup': 'true'", launch_source)
        self.assertIn(
            "'return_to_zero_before_pick': 'false'", launch_source
        )
        self.assertIn(
            "'move_to_named_pregrasp': 'false'", launch_source
        )
        self.assertIn("'random_bag_x_min': '0.45'", launch_source)
        self.assertIn("'random_bag_x_max': '0.64'", launch_source)
        self.assertIn("'random_bag_y_min': '-0.10'", launch_source)
        self.assertIn("'random_bag_y_max': '0.10'", launch_source)
        self.assertIn(
            "'random_platform_height_min': '0.36'", launch_source
        )
        self.assertIn(
            "'random_platform_height_max': '0.52'", launch_source
        )
        self.assertIn("executable='active_observation'", launch_source)
        self.assertIn(
            "executable='sim_active_observation_starter.py'",
            launch_source,
        )

        configuration = yaml.safe_load(
            _read("config/active_observation_wide_go2_sim.yaml")
        )
        observer = configuration[
            "piper_active_observation"
        ]["ros__parameters"]
        waypoints = observer["scan_waypoints"]
        self.assertEqual(len(waypoints), 17 * 6)
        self.assertEqual(min(waypoints[0::6]), -0.90)
        self.assertEqual(max(waypoints[0::6]), 0.90)
        self.assertEqual(min(waypoints[4::6]), -0.55)
        self.assertEqual(max(waypoints[4::6]), 0.95)
        self.assertEqual(waypoints[-6:], observer["safe_park_joints"])
        self.assertEqual(observer["waypoint_dwell_seconds"], 4.0)
        self.assertNotIn("marker_settle_seconds", observer)
        self.assertLessEqual(observer["velocity_scaling_factor"], 0.06)

        starter = _read("scripts/sim_active_observation_starter.py")
        ast.parse(starter)
        self.assertIn("FollowJointTrajectory", starter)
        self.assertIn("JointState", starter)
        self.assertIn("WIDE_GO2_STARTER reached safe_park", starter)
        self.assertIn("_wait_for_measured_safe_park", starter)
        self.assertIn("lost DDS response", starter)
        self.assertIn("self.start_client.call_async", starter)
        self.assertIn("node.wait_for_scene()", starter)
        self.assertIn("node.notify_scene_arm_parked()", starter)
        self.assertLess(
            starter.index("node.move_to_safe_park()"),
            starter.index("node.notify_scene_arm_parked()"),
        )
        self.assertLess(
            starter.index("node.notify_scene_arm_parked()"),
            starter.index("node.wait_for_scene()"),
        )
        self.assertIn("scene_ready_service", starter)

        scene_manager = _read("scripts/sim_random_scene_manager.py")
        ast.parse(scene_manager)
        self.assertIn("GetModelList", scene_manager)
        self.assertIn("ModelStates", scene_manager)
        self.assertIn("'/model_states'", scene_manager)
        self.assertIn("remove_pending_request", scene_manager)
        self.assertIn("WIDE_GO2_SCENE", scene_manager)
        self.assertIn("delete_absence_samples", scene_manager)
        self.assertIn("bag_spawn_clearance", scene_manager)
        self.assertIn("_wait_for_valid_state", scene_manager)
        self.assertIn("refusing to expose an invalid scene", scene_manager)
        self.assertIn("_wait_for_arm_parked", scene_manager)
        self.assertIn("ARM_PARKED", scene_manager)
        self.assertIn("self._delete(self.bag_name)", scene_manager)
        self.assertLess(
            scene_manager.index("self._delete(self.bag_name)"),
            scene_manager.index("bag_spawn_pose = list(self.bag_pose)"),
        )

        base_scene = _read("launch/go2_piper_gazebo.launch.py")
        self.assertIn('"spawn_pickup_platform"', base_scene)
        self.assertIn("condition=IfCondition(", base_scene)
        wide_scene = _read(
            "launch/go2_wide_active_observation_scene.launch.py"
        )
        self.assertIn("'spawn_pickup_platform': 'false'", wide_scene)

        starter_parameters = configuration[
            "sim_active_observation_starter"
        ]["ros__parameters"]
        self.assertEqual(
            starter_parameters["scene_ready_service"],
            "/piper_wide_scene/ready",
        )

    def test_visual_pick_can_keep_fixed_world_lift_target(self):
        source = _read("src/pick_by_xyz.cpp")
        self.assertIn(
            '"perception_use_configured_lift_target"',
            source,
        )
        self.assertIn(
            "Using configured bag-bottom lift target",
            source,
        )
        launch_source = _read("launch/takeaway_bag_pick.launch.py")
        self.assertIn(
            '"perception_use_configured_lift_target": (',
            launch_source,
        )
        configuration = yaml.safe_load(
            _read("config/takeaway_bag_pick.yaml")
        )["pick_takeaway_bag"]["ros__parameters"]
        self.assertEqual(
            configuration["lift_clearance_before_retract"],
            0.05,
        )
        self.assertEqual(configuration["lift_max_tcp_radius"], 0.62)
        self.assertEqual(configuration["lift_retract_segments"], 3)
        self.assertIn("use_retracting_lift", source)
        self.assertIn('"Retracting lift"', source)

    def test_scene_models_are_static_and_well_formed(self):
        for model_path in (
            "models/pickup_platform.sdf",
            "models/drop_platform.sdf",
        ):
            model = _model_root(model_path)

            self.assertIsNotNone(model)
            self.assertEqual(model.findtext("static"), "true")

        drop_platform = _model_root("models/drop_platform.sdf")
        self.assertAlmostEqual(
            _box_top(drop_platform, "collision", "top_collision"),
            DROP_PLATFORM_HEIGHT,
        )

    def test_gripper_and_bag_handle_use_high_friction(self):
        pick_launch = _read("launch/takeaway_bag_pick.launch.py")
        self.assertIn('"takeaway_bag_20x10x10.sdf"', pick_launch)

        piper_root = ElementTree.parse(
            PIPER_DESCRIPTION_ROOT
            / "urdf/piper_description_gazebo.xacro"
        ).getroot()
        for finger_link in ("link7", "link8"):
            surface = piper_root.find(
                f"./gazebo[@reference='{finger_link}']"
            )
            self.assertIsNotNone(surface)
            self.assertEqual(float(surface.findtext("mu1")), 30.0)
            self.assertEqual(float(surface.findtext("mu2")), 30.0)

        bag = _model_root("models/takeaway_bag_20x10x10.sdf")
        visual_size = [
            float(value)
            for value in bag.findtext(
                "./link/visual[@name='bag_visual']/geometry/box/size"
            ).split()
        ]
        collision_size = [
            float(value)
            for value in bag.findtext(
                "./link/collision[@name='bag_collision']/geometry/box/size"
            ).split()
        ]
        self.assertEqual(visual_size, [0.20, 0.10, 0.10])
        self.assertEqual(collision_size, [0.18, 0.08, 0.08])
        self.assertTrue(
            all(
                collision < visual
                for collision, visual in zip(collision_size, visual_size)
            )
        )
        inertial_pose = [
            float(value)
            for value in bag.findtext("./link/inertial/pose").split()
        ]
        self.assertEqual(
            inertial_pose,
            [0.0, 0.0, 0.050, 0.0, 0.0, 0.0],
        )
        handle_collisions = [
            collision
            for collision in bag.findall("./link/collision")
            if collision.get("name", "").startswith("handle_collision_")
        ]
        self.assertEqual(len(handle_collisions), 9)
        for collision in handle_collisions:
            self.assertEqual(
                float(collision.findtext("./surface/friction/ode/mu")),
                10.0,
            )
            self.assertEqual(
                float(collision.findtext("./surface/friction/ode/mu2")),
                10.0,
            )

        centre_grip = bag.find(
            "./link/collision[@name='handle_collision_5']"
        )
        self.assertIsNotNone(centre_grip)
        self.assertIsNone(centre_grip.find("./geometry/cylinder"))
        self.assertEqual(
            [
                float(value)
                for value in centre_grip.findtext(
                    "./geometry/box/size"
                ).split()
            ],
            [0.019101, 0.018, 0.008],
        )
        self.assertEqual(centre_grip.findtext("max_contacts"), "20")
        torsional = centre_grip.find("./surface/friction/torsional")
        self.assertIsNotNone(torsional)
        self.assertEqual(float(torsional.findtext("coefficient")), 10.0)
        self.assertEqual(torsional.findtext("use_patch_radius"), "true")
        self.assertEqual(float(torsional.findtext("patch_radius")), 0.006)
        self.assertEqual(float(torsional.findtext("./ode/slip")), 0.0)

        grasp_plugin = bag.find("./plugin[@name='stable_grasp']")
        self.assertIsNotNone(grasp_plugin)
        self.assertEqual(
            grasp_plugin.get("filename"),
            "libstable_grasp_plugin.so",
        )
        self.assertEqual(grasp_plugin.findtext("parent_model"), "piper")
        self.assertEqual(grasp_plugin.findtext("parent_link"), "link6")
        self.assertEqual(grasp_plugin.findtext("child_link"), "bag_link")
        self.assertEqual(
            float(grasp_plugin.findtext("max_attach_distance")),
            0.30,
        )

    def test_mount_and_pickup_surfaces_are_aligned(self):
        platform = _model_root("models/pickup_platform.sdf")
        static_root = ElementTree.parse(
            GO2_DESCRIPTION_ROOT
            / "urdf/go2_description_static.urdf"
        ).getroot()

        mount_joint = static_root.find(
            "./joint[@name='piper_mount_joint']"
        )
        top_flange = static_root.find(
            "./link[@name='piper_mount']"
            "/collision[@name='top_flange_collision']"
        )
        self.assertIsNotNone(mount_joint)
        self.assertIsNotNone(top_flange)

        mount_origin_z = float(
            mount_joint.find("origin").get("xyz").split()[2]
        )
        flange_origin_z = float(
            top_flange.find("origin").get("xyz").split()[2]
        )
        flange_length = float(
            top_flange.find("./geometry/cylinder").get("length")
        )
        mount_world_top = (
            GO2_BASE_HEIGHT
            + mount_origin_z
            + flange_origin_z
            + flange_length / 2.0
        )

        self.assertAlmostEqual(
            mount_world_top,
            MOUNT_HEIGHT,
        )
        self.assertAlmostEqual(
            _box_top(
                platform,
                "collision",
                "top_collision",
            ),
            MOUNT_HEIGHT,
        )

    def test_official_go2_urdf_and_meshes_are_vendored(self):
        urdf_path = (
            GO2_DESCRIPTION_ROOT
            / "urdf/go2_description.urdf"
        )
        root = ElementTree.parse(urdf_path).getroot()

        self.assertEqual(root.tag, "robot")
        self.assertEqual(root.get("name"), "go2_description")

        mesh_uris = {
            mesh.get("filename")
            for mesh in root.findall(".//mesh")
        }
        expected_uris = {
            f"package://go2_description/dae/{mesh_name}"
            for mesh_name in OFFICIAL_GO2_MESHES
        }
        self.assertEqual(mesh_uris, expected_uris)

        for mesh_name in OFFICIAL_GO2_MESHES:
            self.assertTrue(
                (GO2_DESCRIPTION_ROOT / "dae" / mesh_name).is_file()
            )

    def test_static_go2_has_only_documented_scene_adaptations(self):
        static_urdf_path = (
            GO2_DESCRIPTION_ROOT
            / "urdf/go2_description_static.urdf"
        )
        first_line = static_urdf_path.read_text(
            encoding="utf-8"
        ).splitlines()[0]
        self.assertNotIn("encoding=", first_line)

        official_root = ElementTree.parse(
            GO2_DESCRIPTION_ROOT
            / "urdf/go2_description.urdf"
        ).getroot()
        static_root = ElementTree.parse(static_urdf_path).getroot()

        mount_link = static_root.find(
            "./link[@name='piper_mount']"
        )
        mount_joint = static_root.find(
            "./joint[@name='piper_mount_joint']"
        )
        self.assertIsNotNone(mount_link)
        self.assertIsNotNone(mount_joint)
        self.assertEqual(mount_joint.get("type"), "fixed")
        self.assertEqual(
            mount_joint.find("parent").get("link"),
            "base_link",
        )
        self.assertEqual(
            mount_joint.find("child").get("link"),
            "piper_mount",
        )
        self.assertEqual(len(mount_link.findall("visual")), 13)
        self.assertEqual(len(mount_link.findall("collision")), 3)

        material_names = {
            material.get("name")
            for material in static_root.findall("material")
        }
        self.assertTrue(MOUNT_MATERIALS.issubset(material_names))

        static_root.remove(mount_link)
        static_root.remove(mount_joint)
        for material in list(static_root.findall("material")):
            if material.get("name") in MOUNT_MATERIALS:
                static_root.remove(material)

        mount_gazebo = static_root.find(
            "./gazebo[@reference='piper_mount']"
        )
        self.assertIsNotNone(mount_gazebo)
        self.assertEqual(
            mount_gazebo.findtext("material"),
            "Gazebo/White",
        )
        static_root.remove(mount_gazebo)

        gazebo_elements = static_root.findall("gazebo")
        self.assertEqual(len(gazebo_elements), 1)
        self.assertEqual(
            gazebo_elements[0].findtext("static"),
            "true",
        )
        static_root.remove(gazebo_elements[0])

        standing_rpy = {
            "hip": "0 0 0",
            "thigh": "0 0.8 0",
            "calf": "0 -1.6 0",
        }

        for leg_name in ("FL", "FR", "RL", "RR"):
            for joint_kind, expected_rpy in standing_rpy.items():
                joint_name = f"{leg_name}_{joint_kind}_joint"
                official_joint = official_root.find(
                    f"./joint[@name='{joint_name}']"
                )
                static_joint = static_root.find(
                    f"./joint[@name='{joint_name}']"
                )
                self.assertIsNotNone(official_joint)
                self.assertIsNotNone(static_joint)
                self.assertEqual(official_joint.get("type"), "revolute")
                self.assertEqual(static_joint.get("type"), "fixed")
                self.assertEqual(
                    static_joint.find("origin").get("rpy"),
                    expected_rpy,
                )
                self.assertIsNone(static_joint.find("axis"))
                self.assertIsNone(static_joint.find("limit"))

                official_joint.set("type", "fixed")
                official_joint.find("origin").set("rpy", expected_rpy)
                official_joint.remove(official_joint.find("axis"))
                official_joint.remove(official_joint.find("limit"))

        _remove_formatting_whitespace(official_root)
        _remove_formatting_whitespace(static_root)

        self.assertEqual(
            ElementTree.tostring(static_root),
            ElementTree.tostring(official_root),
        )

    def test_go2_launch_uses_official_model_and_standing_pose(self):
        source = _read("launch/go2_piper_gazebo.launch.py")

        self.assertIn(
            'get_package_share_directory("go2_description")',
            source,
        )
        self.assertIn('"go2_description_static.urdf"', source)
        self.assertIn('"-entity", "go2_official"', source)
        self.assertIn('"-z", GO2_BASE_WORLD_Z', source)
        self.assertIn('"-x", "0.60"', source)
        self.assertIn('"-entity", "takeaway_drop_platform"', source)
        self.assertIn('"drop_platform.sdf"', source)
        self.assertIn('DROP_PLATFORM_X = "0.20"', source)
        self.assertIn('DROP_PLATFORM_Y = "0.50"', source)
        self.assertNotIn("spawn_mount_plate", source)
        self.assertNotIn("piper_mount_plate.sdf", source)
        self.assertNotIn('"-J"', source)
        self.assertIn("SetEnvironmentVariable", source)
        self.assertIn('"GAZEBO_MODEL_PATH"', source)
        self.assertIn('"GAZEBO_MODEL_DATABASE_URI"', source)
        self.assertIn("os.path.dirname(go2_share)", source)
        self.assertIn('os.path.join(demo_share, "models")', source)
        self.assertIn('"/usr/share/gazebo-11/models"', source)
        self.assertIn('"worlds",', source)
        self.assertIn('"go2_piper.world"', source)

        world = ElementTree.parse(
            PACKAGE_ROOT / "worlds/go2_piper.world"
        ).getroot().find("world")
        state_plugin = world.find(
            "./plugin[@filename='libgazebo_ros_state.so']"
        )
        self.assertIsNotNone(state_plugin)
        self.assertGreaterEqual(
            float(state_plugin.findtext("update_rate")),
            10.0,
        )

    def test_scene_and_pick_launches_use_the_same_mount_height(self):
        scene_height = _mount_height_constant(
            "launch/go2_piper_gazebo.launch.py"
        )
        pick_height = _mount_height_constant(
            "launch/go2_takeaway_bag_pick.launch.py"
        )

        self.assertEqual(scene_height, MOUNT_HEIGHT)
        self.assertEqual(pick_height, MOUNT_HEIGHT)

        pick_wrapper = _read("launch/go2_takeaway_bag_pick.launch.py")
        self.assertIn('PLATFORM_X = "0.60"', pick_wrapper)
        self.assertIn(
            'default_value=LaunchConfiguration("randomize_bag_pose")',
            pick_wrapper,
        )
        self.assertIn(
            '"return_to_zero_before_pick",\n            default_value="true"',
            pick_wrapper,
        )
        self.assertIn(
            'DeclareLaunchArgument("zero_named_target", default_value="zero")',
            pick_wrapper,
        )
        self.assertIn('DROP_PLATFORM_X = "0.20"', pick_wrapper)
        self.assertIn('DROP_PLATFORM_Y = "0.50"', pick_wrapper)
        self.assertIn("PLACE_X = DROP_PLATFORM_X", pick_wrapper)
        self.assertIn("PLACE_Y = DROP_PLATFORM_Y", pick_wrapper)
        self.assertIn(
            'DROP_PLATFORM_SURFACE_WORLD_Z = "0.30"',
            pick_wrapper,
        )
        self.assertIn(
            'LIFT_TARGET_BAG_GROUND_WORLD_Z = "0.56"',
            pick_wrapper,
        )
        self.assertIn(
            'DeclareLaunchArgument("place_after_pick", default_value="true")',
            pick_wrapper,
        )
        self.assertIn(
            '"transport_min_bag_ground_z",\n            default_value="0.10"',
            pick_wrapper,
        )
        self.assertIn(
            'DeclareLaunchArgument('
            '"place_retreat_distance", default_value="0.03")',
            pick_wrapper,
        )
        self.assertIn(
            'DeclareLaunchArgument("place_descent_steps", default_value="4")',
            pick_wrapper,
        )

    def test_bag_world_height_is_separate_from_base_relative_height(self):
        source = _read("launch/takeaway_bag_pick.launch.py")

        self.assertIn(
            "bag_world_z = platform_surface_world_z + bag_ground_z",
            source,
        )
        self.assertIn('"-z", str(bag_world_z)', source)
        self.assertIn('"bag_ground_z": bag_base_ground_z', source)
        self.assertIn(
            '"lift_target_bag_ground_z": lift_target_bag_ground_z',
            source,
        )
        self.assertIn('"platform_z": platform_collision_z', source)
        self.assertIn(
            "place_ground_z = place_surface_world_z - piper_base_world_z",
            source,
        )
        self.assertIn('"place_ground_z": place_ground_z', source)

    def test_dynamic_lift_uses_one_world_height_for_every_platform(self):
        launch_module = runpy.run_path(
            PACKAGE_ROOT / "launch/takeaway_bag_pick.launch.py"
        )
        lift_target_base_z = launch_module["_lift_target_base_z"]

        expected_base_target = (
            LIFT_TARGET_BAG_GROUND_WORLD_Z - MOUNT_HEIGHT
        )
        for platform_world_z in (0.32, 0.44, 0.5594):
            target_base_z = lift_target_base_z(
                LIFT_TARGET_BAG_GROUND_WORLD_Z,
                platform_world_z,
                MOUNT_HEIGHT,
            )
            self.assertAlmostEqual(target_base_z, expected_base_target)
            self.assertAlmostEqual(
                target_base_z - (platform_world_z - MOUNT_HEIGHT),
                LIFT_TARGET_BAG_GROUND_WORLD_Z - platform_world_z,
            )

        self.assertAlmostEqual(
            lift_target_base_z(0.56, 0.56, MOUNT_HEIGHT),
            expected_base_target,
        )
        with self.assertRaises(ValueError):
            lift_target_base_z(0.56, 0.561, MOUNT_HEIGHT)

    def test_random_scene_sampling_is_reproducible_and_bounded(self):
        launch_module = runpy.run_path(
            PACKAGE_ROOT / "launch/takeaway_bag_pick.launch.py"
        )
        sample_scene = launch_module["_sample_scene"]
        arguments = {
            "fixed_pose": (0.47, 0.0, 1.57079632679),
            "fixed_platform_surface_world_z": MOUNT_HEIGHT,
            "randomize_bag_pose": True,
            "randomize_platform_height": True,
            "random_seed": 42,
            "x_bounds": (0.475, 0.60),
            "y_bounds": (-0.07, 0.07),
            "yaw_bounds": (1.39626340160, 1.74532925199),
            "platform_height_bounds": (0.32, 0.56),
        }

        first = sample_scene(**arguments)
        second = sample_scene(**arguments)

        self.assertEqual(first, second)
        self.assertGreaterEqual(first[0], arguments["x_bounds"][0])
        self.assertLessEqual(first[0], arguments["x_bounds"][1])
        self.assertGreaterEqual(first[1], arguments["y_bounds"][0])
        self.assertLessEqual(first[1], arguments["y_bounds"][1])
        self.assertGreaterEqual(first[2], arguments["yaw_bounds"][0])
        self.assertLessEqual(first[2], arguments["yaw_bounds"][1])
        self.assertGreaterEqual(
            first[3],
            arguments["platform_height_bounds"][0],
        )
        self.assertLessEqual(
            first[3],
            arguments["platform_height_bounds"][1],
        )
        self.assertEqual(first[4], 42)

        # The complete 0.20 x 0.10 m bag footprint stays on the
        # 0.45 x 0.42 m platform for the default randomized yaw range.
        half_x = (
            abs(math.cos(first[2])) * 0.20 / 2.0
            + abs(math.sin(first[2])) * 0.10 / 2.0
        )
        half_y = (
            abs(math.sin(first[2])) * 0.20 / 2.0
            + abs(math.cos(first[2])) * 0.10 / 2.0
        )
        self.assertGreaterEqual(
            first[0] - half_x,
            PLATFORM_CENTER_X - 0.45 / 2.0,
        )
        self.assertLessEqual(
            first[0] + half_x,
            PLATFORM_CENTER_X + 0.45 / 2.0,
        )
        self.assertGreaterEqual(first[1] - half_y, -0.21)
        self.assertLessEqual(first[1] + half_y, 0.21)

        with self.assertRaises(ValueError):
            sample_scene(
                fixed_pose=arguments["fixed_pose"],
                fixed_platform_surface_world_z=MOUNT_HEIGHT,
                randomize_bag_pose=True,
                randomize_platform_height=True,
                random_seed=42,
                x_bounds=(0.60, 0.475),
                y_bounds=arguments["y_bounds"],
                yaw_bounds=arguments["yaw_bounds"],
                platform_height_bounds=(0.32, 0.56),
            )

    def test_randomized_platform_changes_height_without_leaving_floor(self):
        launch_module = runpy.run_path(
            PACKAGE_ROOT / "launch/takeaway_bag_pick.launch.py"
        )
        platform_model_xml = launch_module["_platform_model_xml"]

        for surface_height in (0.32, 0.56):
            root = ElementTree.fromstring(
                platform_model_xml(
                    PACKAGE_ROOT / "models/pickup_platform.sdf",
                    surface_height,
                )
            )
            model = root.find("model")
            pedestal = model.find(
                "./link/collision[@name='pedestal_collision']"
            )
            top = model.find("./link/collision[@name='top_collision']")

            pedestal_z = float(pedestal.findtext("pose").split()[2])
            pedestal_height = float(
                pedestal.findtext("./geometry/box/size").split()[2]
            )
            top_z = float(top.findtext("pose").split()[2])
            top_height = float(
                top.findtext("./geometry/box/size").split()[2]
            )

            self.assertAlmostEqual(
                pedestal_z - pedestal_height / 2.0,
                0.0,
            )
            self.assertAlmostEqual(
                top_z + top_height / 2.0,
                surface_height,
            )

    def test_moveit_mounted_workspace_configuration_is_valid(self):
        joint_limits = yaml.safe_load(
            (MOVEIT_CONFIG_ROOT / "joint_limits.yaml").read_text(
                encoding="utf-8"
            )
        )
        expected_arm_joints = {
            f"joint{index}" for index in range(1, 7)
        }
        configured_joints = set(joint_limits["joint_limits"])

        self.assertTrue(expected_arm_joints.issubset(configured_joints))
        self.assertNotIn("joint1.0", configured_joints)
        self.assertNotIn("joint3.0", configured_joints)
        self.assertIsInstance(
            joint_limits["default_velocity_scaling_factor"],
            float,
        )
        expected_position_limits = {
            "joint1": (-2.718, 2.718),
            "joint2": (-0.10, 3.24),
            "joint3": (-3.067, 0.10),
            "joint4": (-1.845, 1.845),
            "joint5": (-1.32, 1.32),
            "joint6": (-2.1944, 2.1944),
        }
        for joint_name, (minimum, maximum) in (
            expected_position_limits.items()
        ):
            limit = joint_limits["joint_limits"][joint_name]
            self.assertTrue(limit["has_position_limits"])
            self.assertAlmostEqual(limit["min_position"], minimum)
            self.assertAlmostEqual(limit["max_position"], maximum)

        gazebo_description = ElementTree.parse(
            PIPER_DESCRIPTION_ROOT
            / "urdf/piper_description_gazebo.xacro"
        ).getroot()
        for joint_name, (minimum, maximum) in (
            expected_position_limits.items()
        ):
            urdf_limit = gazebo_description.find(
                f"./joint[@name='{joint_name}']/limit"
            )
            self.assertIsNotNone(urdf_limit)
            self.assertAlmostEqual(float(urdf_limit.get("lower")), minimum)
            self.assertAlmostEqual(float(urdf_limit.get("upper")), maximum)

        kinematics = yaml.safe_load(
            (MOVEIT_CONFIG_ROOT / "kinematics.yaml").read_text(
                encoding="utf-8"
            )
        )
        self.assertGreaterEqual(
            kinematics["arm"]["kinematics_solver_timeout"],
            0.05,
        )

        sensors = yaml.safe_load(
            (MOVEIT_CONFIG_ROOT / "sensors_3d.yaml").read_text(
                encoding="utf-8"
            )
        )
        self.assertEqual(sensors["sensors"], [])

        picker_source = (
            PACKAGE_ROOT / "src/pick_by_xyz.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("arm.setWorkspace(", picker_source)
        self.assertIn('"workspace_max_x", 0.90', picker_source)
        picker_config = yaml.safe_load(
            (PACKAGE_ROOT / "config/takeaway_bag_pick.yaml").read_text(
                encoding="utf-8"
            )
        )["pick_takeaway_bag"]["ros__parameters"]
        real_picker_config = yaml.safe_load(
            (
                PACKAGE_ROOT / "config/takeaway_bag_pick_real.yaml"
            ).read_text(encoding="utf-8")
        )["pick_takeaway_bag"]["ros__parameters"]
        self.assertEqual(picker_config["workspace_max_x"], 0.90)
        self.assertEqual(real_picker_config["workspace_max_x"], 0.90)
        self.assertIn(
            "applyMountedSceneCollisionGeometry(",
            picker_source,
        )
        self.assertIn(
            "bag_yaw - reference_bag_yaw",
            picker_source,
        )
        self.assertIn(
            "if (return_to_zero_before_pick)",
            picker_source,
        )
        self.assertIn(
            "zero_named_target))",
            picker_source,
        )
        workflow_markers = [
            "Raising joint5 after lift before rotation",
            "joint5-shaped side-platform centre high target",
            "preset release target",
            "Atomically handing gripper hold",
            "Retracting gripper from front to back",
            "Returning arm to final named target",
        ]
        workflow_offsets = [
            picker_source.index(marker) for marker in workflow_markers
        ]
        self.assertEqual(workflow_offsets, sorted(workflow_offsets))
        self.assertIn(
            "direct_lift_target_bag_ground_z - bag_ground_z",
            picker_source,
        )
        self.assertIn("direct_lift_distance", picker_source)
        self.assertIn("planAndExecuteJointTarget(", picker_source)
        self.assertIn("force_manager.startGrasp", picker_source)
        self.assertNotIn("inward_place_azimuth", picker_source)
        self.assertIn("place_pose.orientation =", picker_source)
        self.assertIn("grasp_orientation;", picker_source)
        self.assertIn("Carry wrist check:", picker_source)
        self.assertIn("max_carry_wrist_rotation", picker_source)
        self.assertIn(
            "tf2::Vector3(0.0, 0.0, -1.0)",
            picker_source,
        )
        self.assertIn(
            "place_retreat_direction.setZ(0.0)",
            picker_source,
        )
        self.assertIn("Using dedicated loaded-place scaling:", picker_source)
        self.assertIn("carry_velocity_scaling_factor", picker_source)
        self.assertIn("carry_acceleration_scaling_factor", picker_source)
        self.assertIn("post_lift_joint5_raise_angle", picker_source)
        self.assertIn("lift_velocity_scaling_factor", picker_source)
        self.assertIn("lift_acceleration_scaling_factor", picker_source)
        self.assertIn("Cartesian trajectory slowed", picker_source)
        self.assertIn("setGazeboGraspLock(", picker_source)
        self.assertIn("use_gazebo_grasp_lock", picker_source)
        self.assertIn("carry_high_target", picker_source)
        self.assertIn(
            'carry_high_target["joint5"] -=',
            picker_source,
        )
        self.assertIn(
            "moveCartesianInSegments(",
            picker_source,
        )
        self.assertIn(
            "makeBoxObstacle(frame_id, drop_platform)",
            picker_source,
        )

        semantic_model = ElementTree.parse(
            MOVEIT_CONFIG_ROOT / "piper.srdf"
        ).getroot()
        zero_state = semantic_model.find(
            "./group_state[@name='zero'][@group='arm']"
        )
        self.assertIsNotNone(zero_state)
        zero_joints = {
            joint.get("name"): float(joint.get("value"))
            for joint in zero_state.findall("joint")
        }
        self.assertEqual(
            zero_joints,
            {f"joint{index}": 0.0 for index in range(1, 7)},
        )

        pick_config = yaml.safe_load(
            (PACKAGE_ROOT / "config/takeaway_bag_pick.yaml").read_text(
                encoding="utf-8"
            )
        )["pick_takeaway_bag"]["ros__parameters"]
        self.assertEqual(pick_config["bag_x"], 0.47)
        self.assertEqual(pick_config["platform_x"], PLATFORM_CENTER_X)
        self.assertFalse(pick_config["return_to_zero_before_pick"])
        self.assertEqual(pick_config["zero_named_target"], "zero")
        self.assertFalse(pick_config["place_after_pick"])
        self.assertFalse(pick_config["return_to_zero_after_pick"])
        self.assertEqual(pick_config["place_x"], PLACE_X)
        self.assertEqual(pick_config["place_y"], PLACE_Y)
        self.assertEqual(
            pick_config["transport_min_bag_ground_z"],
            0.10,
        )
        self.assertAlmostEqual(
            pick_config["lift_target_bag_ground_z"],
            LIFT_TARGET_BAG_GROUND_WORLD_Z - MOUNT_HEIGHT,
        )
        self.assertEqual(
            pick_config["lift_velocity_scaling_factor"],
            0.10,
        )
        self.assertEqual(
            pick_config["lift_acceleration_scaling_factor"],
            0.01,
        )
        self.assertEqual(pick_config["place_descent_steps"], 4)
        self.assertEqual(pick_config["place_release_clearance"], 0.02)
        self.assertEqual(pick_config["pre_release_settle_seconds"], 1.0)
        self.assertTrue(pick_config["use_preset_place_joints"])
        self.assertEqual(pick_config["max_carry_wrist_rotation"], 0.80)
        self.assertEqual(pick_config["carry_velocity_scaling_factor"], 0.04)
        self.assertEqual(
            pick_config["carry_acceleration_scaling_factor"],
            0.004,
        )
        self.assertEqual(
            pick_config["post_lift_joint5_raise_angle"],
            0.0,
        )
        self.assertEqual(pick_config["gripper_force"], 8.0)
        self.assertTrue(pick_config["use_gazebo_grasp_lock"])
        self.assertEqual(
            pick_config["preset_place_high_joints"],
            [
                1.190294,
                1.883355,
                -1.279222,
                -0.000014,
                -0.437725,
                1.570815,
            ],
        )
        self.assertEqual(
            pick_config["preset_place_release_joints"],
            [
                1.190296,
                2.424946,
                -1.150109,
                -0.000004,
                -1.108429,
                1.570804,
            ],
        )
        self.assertEqual(pick_config["place_retreat_distance"], 0.03)
        self.assertEqual(pick_config["place_retreat_steps"], 3)
        self.assertAlmostEqual(
            pick_config["place_ground_z"],
            DROP_PLATFORM_HEIGHT - MOUNT_HEIGHT,
        )


if __name__ == "__main__":
    unittest.main()
