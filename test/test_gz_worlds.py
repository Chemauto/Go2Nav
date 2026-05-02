import pathlib
import unittest
import xml.etree.ElementTree as ET


REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
WORLDS_DIR = REPO_ROOT / "worlds"


def _world_root(world_name: str) -> ET.Element:
    return ET.parse(WORLDS_DIR / world_name).getroot().find("world")


def _plugins(world_name: str) -> set[tuple[str, str]]:
    world = _world_root(world_name)
    assert world is not None
    return {
        (plugin.attrib.get("name", ""), plugin.attrib.get("filename", ""))
        for plugin in world.findall("plugin")
    }


def _corridor_link_names(world_name: str) -> set[str]:
    world = _world_root(world_name)
    assert world is not None
    corridor = world.find("./model[@name='EnvTestCorridor']")
    assert corridor is not None
    return {link.attrib["name"] for link in corridor.findall("link")}


class GazeboWorldConfigTest(unittest.TestCase):
    def test_harmonic_worlds_include_physics_system(self) -> None:
        expected = ("gz::sim::systems::Physics", "gz-sim-physics-system")
        for world_name in ("wpb_simple.world", "robocup_home.world"):
            with self.subTest(world=world_name):
                self.assertIn(expected, _plugins(world_name))

    def test_harmonic_worlds_include_scene_broadcaster(self) -> None:
        expected = (
            "gz::sim::systems::SceneBroadcaster",
            "gz-sim-scene-broadcaster-system",
        )
        for world_name in ("wpb_simple.world", "robocup_home.world"):
            with self.subTest(world=world_name):
                self.assertIn(expected, _plugins(world_name))

    def test_lidar_worlds_include_sensors_system(self) -> None:
        expected = ("gz::sim::systems::Sensors", "gz-sim-sensors-system")
        for world_name in ("wpb_simple.world", "robocup_home.world"):
            with self.subTest(world=world_name):
                self.assertIn(expected, _plugins(world_name))

    def test_wpb_simple_world_has_user_camera_pose(self) -> None:
        world = _world_root("wpb_simple.world")
        assert world is not None
        pose = world.find("./gui/camera/pose")
        self.assertIsNotNone(pose)
        self.assertTrue((pose.text or "").strip())

    def test_envtest_worlds_exist(self) -> None:
        for world_name in (
            "Scene0.world",
            "Scene1.world",
            "Scene2.world",
            "Scene3.world",
            "Scene4.world",
        ):
            with self.subTest(world=world_name):
                self.assertTrue((WORLDS_DIR / world_name).is_file())

    def test_envtest_worlds_include_required_harmonic_plugins(self) -> None:
        expected_plugins = (
            ("gz::sim::systems::Physics", "gz-sim-physics-system"),
            ("gz::sim::systems::UserCommands", "gz-sim-user-commands-system"),
            ("gz::sim::systems::SceneBroadcaster", "gz-sim-scene-broadcaster-system"),
            ("gz::sim::systems::Sensors", "gz-sim-sensors-system"),
        )
        for world_name in (
            "Scene0.world",
            "Scene1.world",
            "Scene2.world",
            "Scene3.world",
            "Scene4.world",
        ):
            with self.subTest(world=world_name):
                plugins = _plugins(world_name)
                for expected in expected_plugins:
                    self.assertIn(expected, plugins)

    def test_envtest_world_layouts_match_expected_obstacle_sets(self) -> None:
        expected_link_sets = {
            "Scene0.world": {"left_wall", "right_wall", "end_wall"},
            "Scene1.world": {"left_wall", "right_wall", "end_wall", "left_low_obstacle"},
            "Scene2.world": {
                "left_wall",
                "right_wall",
                "end_wall",
                "left_low_obstacle",
                "right_low_obstacle",
            },
            "Scene3.world": {
                "left_wall",
                "right_wall",
                "end_wall",
                "left_low_obstacle",
                "right_high_obstacle",
            },
            "Scene4.world": {
                "left_wall",
                "right_wall",
                "end_wall",
                "left_high_obstacle",
                "right_high_obstacle",
                "support_box",
            },
        }
        for world_name, expected_links in expected_link_sets.items():
            with self.subTest(world=world_name):
                self.assertEqual(_corridor_link_names(world_name), expected_links)


if __name__ == "__main__":
    unittest.main()
