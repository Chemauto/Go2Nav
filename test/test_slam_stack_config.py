import pathlib
import unittest


REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
LAUNCH_DIR = REPO_ROOT / "launch"


class SlamStackConfigTest(unittest.TestCase):
    def read_asset(self, relative_path: str) -> str:
        asset_path = REPO_ROOT / relative_path
        self.assertTrue(asset_path.is_file(), f"missing asset: {asset_path}")
        return asset_path.read_text()

    def assert_contains_all(self, text: str, expected_fragments: tuple[str, ...]) -> None:
        for fragment in expected_fragments:
            self.assertIn(fragment, text)

    def test_slam_launch_uses_official_online_sync_launch(self) -> None:
        launch_text = (LAUNCH_DIR / "slam.launch.py").read_text()
        self.assertIn("online_sync_launch.py", launch_text)
        self.assertIn("slam_params_file", launch_text)

    def test_nav_diff_base_urdf_declares_navigation_base_assets(self) -> None:
        urdf_text = self.read_asset("urdf/nav_diff_base.urdf.xacro")
        self.assert_contains_all(
            urdf_text,
            (
                'joint name="left_wheel_joint" type="continuous"',
                'joint name="right_wheel_joint" type="continuous"',
                'link name="base_footprint"',
                'link name="laser_link"',
                '$(find wpr_simulation2)/urdf/nav_diff_base.gazebo.xacro',
                '$(find wpr_simulation2)/urdf/nav_diff_base.ros2_control.xacro',
            ),
        )

    def test_nav_diff_base_urdf_offsets_support_polygon_and_adds_wheel_dynamics(self) -> None:
        urdf_text = self.read_asset("urdf/nav_diff_base.urdf.xacro")
        self.assert_contains_all(
            urdf_text,
            (
                '<xacro:property name="wheel_x_offset" value="0.08"/>',
                '<xacro:property name="caster_x_offset" value="-0.20"/>',
                '<origin xyz="${wheel_x_offset} ${wheel_separation / 2.0} ${-base_height / 2.0}" rpy="0 0 0"/>',
                '<origin xyz="${wheel_x_offset} ${-wheel_separation / 2.0} ${-base_height / 2.0}" rpy="0 0 0"/>',
                'xyz="${caster_x_offset} 0 ${-(wheel_radius + (base_height / 2.0) - caster_radius)}"',
                '<dynamics damping="0.2" friction="0.1"/>',
            ),
        )

    def test_nav_diff_base_gazebo_xacro_declares_control_and_lidar(self) -> None:
        gazebo_text = self.read_asset("urdf/nav_diff_base.gazebo.xacro")
        self.assert_contains_all(
            gazebo_text,
            (
                "gz_ros2_control-system",
                "gpu_lidar",
                "/scan",
                "<gz_frame_id>laser_link</gz_frame_id>",
            ),
        )

    def test_nav_diff_base_ros2_control_xacro_exports_drive_interfaces(self) -> None:
        control_text = self.read_asset("urdf/nav_diff_base.ros2_control.xacro")
        self.assert_contains_all(
            control_text,
            (
                "gz_ros2_control/GazeboSimSystem",
                'joint name="left_wheel_joint"',
                'joint name="right_wheel_joint"',
                'command_interface name="velocity"',
            ),
        )

    def test_nav_diff_base_controllers_yaml_configures_diff_drive(self) -> None:
        controller_text = self.read_asset("config/nav_diff_base_controllers.yaml")
        self.assert_contains_all(
            controller_text,
            (
                "diff_drive_controller/DiffDriveController",
                "left_wheel_joint",
                "right_wheel_joint",
                "base_frame_id: base_footprint",
                "odom_frame_id: odom",
                "enable_odom_tf: true",
                "cmd_vel_timeout: 0.5",
            ),
        )
        self.assertNotIn("use_stamped_vel", controller_text)


if __name__ == "__main__":
    unittest.main()
