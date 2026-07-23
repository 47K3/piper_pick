import ast
import re
import unittest
from pathlib import Path
from xml.etree import ElementTree


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = PACKAGE_ROOT.parents[1]
MOUNT_HEIGHT = 0.44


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


class Go2SceneAssetTests(unittest.TestCase):
    def test_launch_files_are_valid_python(self):
        launch_files = [
            PACKAGE_ROOT / "launch/takeaway_bag_pick.launch.py",
            PACKAGE_ROOT / "launch/go2_piper_gazebo.launch.py",
            PACKAGE_ROOT / "launch/go2_takeaway_bag_pick.launch.py",
            REPOSITORY_ROOT
            / "src/piper_sim/piper_gazebo/launch/piper_with_gripper"
            / "piper_gazebo.launch.py",
        ]

        for launch_file in launch_files:
            ast.parse(
                launch_file.read_text(encoding="utf-8"),
                filename=str(launch_file),
            )

    def test_scene_models_are_static_and_well_formed(self):
        go2 = _model_root("models/go2_static_proxy.sdf")
        platform = _model_root("models/pickup_platform.sdf")

        self.assertIsNotNone(go2)
        self.assertIsNotNone(platform)
        self.assertEqual(go2.findtext("static"), "true")
        self.assertEqual(platform.findtext("static"), "true")

    def test_mount_and_pickup_surfaces_are_aligned(self):
        go2 = _model_root("models/go2_static_proxy.sdf")
        platform = _model_root("models/pickup_platform.sdf")

        self.assertAlmostEqual(
            _box_top(
                go2,
                "collision",
                "mount_plate_collision",
            ),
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

    def test_scene_and_pick_launches_use_the_same_mount_height(self):
        scene_height = _mount_height_constant(
            "launch/go2_piper_gazebo.launch.py"
        )
        pick_height = _mount_height_constant(
            "launch/go2_takeaway_bag_pick.launch.py"
        )

        self.assertEqual(scene_height, MOUNT_HEIGHT)
        self.assertEqual(pick_height, MOUNT_HEIGHT)

    def test_bag_world_height_is_separate_from_base_relative_height(self):
        source = _read("launch/takeaway_bag_pick.launch.py")

        self.assertIn(
            "bag_world_z = support_surface_world_z + bag_ground_z",
            source,
        )
        self.assertIn('"-z", str(bag_world_z)', source)
        self.assertIn('"bag_ground_z": bag_ground_z', source)


if __name__ == "__main__":
    unittest.main()
