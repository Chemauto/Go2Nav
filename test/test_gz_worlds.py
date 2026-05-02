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


if __name__ == "__main__":
    unittest.main()
