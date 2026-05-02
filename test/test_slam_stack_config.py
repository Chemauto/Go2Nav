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
                '<origin xyz="${wheel_x_offset} ${wheel_separation / 2.0} ${-base_height / 2.0}" rpy="${-pi / 2.0} 0 0"/>',
                '<origin xyz="${wheel_x_offset} ${-wheel_separation / 2.0} ${-base_height / 2.0}" rpy="${-pi / 2.0} 0 0"/>',
                '<axis xyz="0 0 1"/>',
                'xyz="${caster_x_offset} 0 ${-(wheel_radius + (base_height / 2.0) - caster_radius)}"',
                '<dynamics damping="0.2" friction="0.1"/>',
            ),
        )

    def test_nav_diff_base_gazebo_xacro_declares_diff_drive_and_lidar(self) -> None:
        gazebo_text = self.read_asset("urdf/nav_diff_base.gazebo.xacro")
        self.assert_contains_all(
            gazebo_text,
            (
                "gz::sim::systems::DiffDrive",
                "gpu_lidar",
                "/scan",
                "/cmd_vel",
                "/odom",
                "/tf",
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

    def test_spawn_launch_uses_nav_diff_base_robot_description_topic(self) -> None:
        launch_text = self.read_asset("launch/spawn_wpb_lidar.launch.py")
        self.assert_contains_all(
            launch_text,
            (
                "nav_diff_base.urdf.xacro",
                "xacro.process_file",
                "'robot_description': robot_description",
                "package='ros_gz_sim'",
                "executable='create'",
                "'-topic', 'robot_description'",
                "'-name', 'wpb_home'",
                "pose_x",
                "pose_y",
                "pose_theta",
            ),
        )
        self.assertNotIn("wpb_home_lidar_gz.sdf", launch_text)
        self.assertNotIn("'-file'", launch_text)

    def test_spawn_launch_bridges_native_diff_drive_topics(self) -> None:
        launch_text = self.read_asset("launch/spawn_wpb_lidar.launch.py")
        self.assert_contains_all(
            launch_text,
            (
                "package='ros_gz_bridge'",
                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                "package='robot_state_publisher'",
                "'use_sim_time': True",
                "package='wpr_simulation2'",
                "executable='odom_tf_broadcaster.py'",
            ),
        )
        self.assertNotIn("controller_manager", launch_text)
        self.assertNotIn("cmd_vel_stamper.py", launch_text)
        self.assertNotIn("/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V", launch_text)

    def test_cmd_vel_stamper_adapts_twist_to_twist_stamped(self) -> None:
        adapter_text = self.read_asset("src/cmd_vel_stamper.py")
        self.assert_contains_all(
            adapter_text,
            (
                "from geometry_msgs.msg import Twist, TwistStamped",
                "create_subscription(Twist, '/cmd_vel'",
                "create_publisher(TwistStamped, '/diff_drive_base_controller/cmd_vel'",
                "stamped.header.stamp = self.get_clock().now().to_msg()",
                "stamped.twist = msg",
            ),
        )

    def test_odom_tf_broadcaster_converts_odom_to_tf(self) -> None:
        broadcaster_text = self.read_asset("src/odom_tf_broadcaster.py")
        self.assert_contains_all(
            broadcaster_text,
            (
                "TransformBroadcaster",
                "create_subscription(Odometry, '/odom'",
                "transform.child_frame_id = msg.child_frame_id or 'base_footprint'",
                "self._broadcaster.sendTransform(transform)",
            ),
        )

    def test_build_files_install_nav_assets_and_adapter_dependencies(self) -> None:
        cmake_text = self.read_asset("CMakeLists.txt")
        self.assert_contains_all(
            cmake_text,
            (
                "install(DIRECTORY",
                "urdf",
                "src/cmd_vel_stamper.py",
                "src/odom_tf_broadcaster.py",
            ),
        )

        package_text = self.read_asset("package.xml")
        self.assert_contains_all(
            package_text,
            (
                "<depend>xacro</depend>",
                "<depend>ros2_control</depend>",
                "<depend>gz_ros2_control</depend>",
                "<depend>diff_drive_controller</depend>",
                "<depend>joint_state_broadcaster</depend>",
                "<depend>geometry_msgs</depend>",
                "<depend>tf2_ros</depend>",
            ),
        )


if __name__ == "__main__":
    unittest.main()
