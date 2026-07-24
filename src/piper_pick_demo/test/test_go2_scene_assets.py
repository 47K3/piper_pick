import ast
import re
import unittest
from pathlib import Path
from xml.etree import ElementTree


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = PACKAGE_ROOT.parents[1]
GO2_DESCRIPTION_ROOT = REPOSITORY_ROOT / "src/go2_description"
MOUNT_HEIGHT = 0.44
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
        mount = _model_root("models/piper_mount_plate.sdf")
        platform = _model_root("models/pickup_platform.sdf")

        self.assertIsNotNone(mount)
        self.assertIsNotNone(platform)
        self.assertEqual(mount.findtext("static"), "true")
        self.assertEqual(platform.findtext("static"), "true")

    def test_mount_and_pickup_surfaces_are_aligned(self):
        mount = _model_root("models/piper_mount_plate.sdf")
        platform = _model_root("models/pickup_platform.sdf")

        self.assertAlmostEqual(
            _box_top(
                mount,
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
        self.assertNotIn('"-J"', source)
        self.assertIn("SetEnvironmentVariable", source)
        self.assertIn('"GAZEBO_MODEL_PATH"', source)
        self.assertIn('"GAZEBO_MODEL_DATABASE_URI"', source)
        self.assertIn("os.path.dirname(go2_share)", source)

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
