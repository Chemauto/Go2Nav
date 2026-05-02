# Navigation Base Replacement Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the unstable `wpb_home` drive base with a simple differential-drive navigation base while keeping `wpr_simulation2` launch entrypoints and `/cmd_vel`, `/scan`, `/odom`, `/tf` contracts stable.

**Architecture:** Keep the existing `wpr_simulation2` world, object spawning, and SLAM launch stack, but replace the robot internals with a URDF/xacro-based navigation base using `gz_ros2_control` plus standard `diff_drive_controller`. Use ROS-native odometry / TF from the controller path and only bridge Gazebo topics that remain simulation-native, primarily `/scan` and `/clock`.

**Tech Stack:** ROS 2 Jazzy, Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`), `robot_state_publisher`, `xacro`, `diff_drive_controller`, Python `unittest`, `colcon`

---

## File Structure

**Create**

- `urdf/nav_diff_base.urdf.xacro`
  Responsibility: define the simplified navigation base geometry, wheel joints, fixed base / laser frames, and include the Gazebo and ros2_control xacros.
- `urdf/nav_diff_base.gazebo.xacro`
  Responsibility: attach Gazebo-specific plugins and the 2D lidar sensor to the navigation base.
- `urdf/nav_diff_base.ros2_control.xacro`
  Responsibility: declare `gz_ros2_control` hardware interfaces for the two wheel joints.
- `config/nav_diff_base_controllers.yaml`
  Responsibility: configure `controller_manager`, `joint_state_broadcaster`, and `diff_drive_controller` with the stable `/cmd_vel`, `/odom`, and `odom -> base_footprint` behavior required by SLAM.

**Modify**

- `launch/spawn_wpb_lidar.launch.py`
  Responsibility: stop spawning the legacy SDF model, publish the new URDF robot description, spawn the robot from `robot_description`, bridge only the remaining Gazebo-native topics, and spawn ROS controllers in the correct order.
- `test/test_slam_stack_config.py`
  Responsibility: replace legacy `wpb_home_lidar` assertions with navigation-base contract checks for the new URDF, controller config, and launch wiring.
- `CMakeLists.txt`
  Responsibility: install the new `urdf/` directory with the package share tree.
- `package.xml`
  Responsibility: declare the runtime dependencies required by the new controller stack and xacro-based robot description.

**Leave Unchanged**

- `launch/slam.launch.py`
- `launch/robocup_home.launch.py`
- `launch/spawn_objects.launch.py`
- `worlds/robocup_home.world`
- `test/test_gz_worlds.py`

Those files already define the desired top-level mapping workflow and world behavior.

### Task 1: Create the Navigation Base Assets

**Files:**
- Create: `urdf/nav_diff_base.urdf.xacro`
- Create: `urdf/nav_diff_base.gazebo.xacro`
- Create: `urdf/nav_diff_base.ros2_control.xacro`
- Create: `config/nav_diff_base_controllers.yaml`
- Modify: `test/test_slam_stack_config.py`
- Test: `test/test_slam_stack_config.py`

- [ ] **Step 1: Write the failing test**

Replace `test/test_slam_stack_config.py` with this navigation-base contract suite:

```python
import pathlib
import unittest


REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
LAUNCH_DIR = REPO_ROOT / "launch"
URDF_DIR = REPO_ROOT / "urdf"
CONFIG_DIR = REPO_ROOT / "config"


class SlamStackConfigTest(unittest.TestCase):
    def test_slam_launch_uses_official_online_sync_launch(self) -> None:
        launch_text = (LAUNCH_DIR / "slam.launch.py").read_text()
        self.assertIn("online_sync_launch.py", launch_text)
        self.assertIn("slam_params_file", launch_text)

    def test_navigation_base_urdf_has_drive_joints_and_laser_frame(self) -> None:
        urdf_text = (URDF_DIR / "nav_diff_base.urdf.xacro").read_text()
        self.assertIn('<joint name="left_wheel_joint" type="continuous">', urdf_text)
        self.assertIn('<joint name="right_wheel_joint" type="continuous">', urdf_text)
        self.assertIn('<link name="base_footprint"/>', urdf_text)
        self.assertIn('<link name="laser_link">', urdf_text)
        self.assertIn('xacro:include filename="$(find wpr_simulation2)/urdf/nav_diff_base.gazebo.xacro"', urdf_text)
        self.assertIn('xacro:include filename="$(find wpr_simulation2)/urdf/nav_diff_base.ros2_control.xacro"', urdf_text)

    def test_navigation_base_gazebo_xacro_has_gpu_lidar_and_gz_ros2_control(self) -> None:
        gazebo_text = (URDF_DIR / "nav_diff_base.gazebo.xacro").read_text()
        self.assertIn('gz_ros2_control-system', gazebo_text)
        self.assertIn('gpu_lidar', gazebo_text)
        self.assertIn('/scan', gazebo_text)

    def test_navigation_base_ros2_control_exports_velocity_interfaces(self) -> None:
        control_text = (URDF_DIR / "nav_diff_base.ros2_control.xacro").read_text()
        self.assertIn('gz_ros2_control/GazeboSimSystem', control_text)
        self.assertIn('<joint name="left_wheel_joint">', control_text)
        self.assertIn('<joint name="right_wheel_joint">', control_text)
        self.assertIn('<command_interface name="velocity">', control_text)

    def test_controller_config_uses_diff_drive_controller_with_nav_frames(self) -> None:
        controller_text = (CONFIG_DIR / "nav_diff_base_controllers.yaml").read_text()
        self.assertIn('diff_drive_controller/DiffDriveController', controller_text)
        self.assertIn('left_wheel_names: ["left_wheel_joint"]', controller_text)
        self.assertIn('right_wheel_names: ["right_wheel_joint"]', controller_text)
        self.assertIn('base_frame_id: base_footprint', controller_text)
        self.assertIn('odom_frame_id: odom', controller_text)
        self.assertIn('enable_odom_tf: true', controller_text)
        self.assertIn('use_stamped_vel: false', controller_text)


if __name__ == "__main__":
    unittest.main()
```

- [ ] **Step 2: Run test to verify it fails**

Run:

```bash
python -m unittest /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_slam_stack_config.py
```

Expected:

- FAIL because `urdf/nav_diff_base.urdf.xacro`, `urdf/nav_diff_base.gazebo.xacro`, `urdf/nav_diff_base.ros2_control.xacro`, and `config/nav_diff_base_controllers.yaml` do not exist yet

- [ ] **Step 3: Write minimal implementation**

Create `urdf/nav_diff_base.urdf.xacro`:

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="nav_diff_base">
  <xacro:property name="base_length" value="0.40"/>
  <xacro:property name="base_width" value="0.30"/>
  <xacro:property name="base_height" value="0.10"/>
  <xacro:property name="wheel_radius" value="0.05"/>
  <xacro:property name="wheel_width" value="0.04"/>
  <xacro:property name="wheel_separation" value="0.30"/>
  <xacro:property name="caster_radius" value="0.03"/>

  <xacro:include filename="$(find wpr_simulation2)/urdf/nav_diff_base.ros2_control.xacro"/>
  <xacro:include filename="$(find wpr_simulation2)/urdf/nav_diff_base.gazebo.xacro"/>

  <link name="base_footprint"/>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 ${base_height / 2}" rpy="0 0 0"/>
      <geometry>
        <box size="${base_length} ${base_width} ${base_height}"/>
      </geometry>
    </visual>
    <collision>
      <origin xyz="0 0 ${base_height / 2}" rpy="0 0 0"/>
      <geometry>
        <box size="${base_length} ${base_width} ${base_height}"/>
      </geometry>
    </collision>
    <inertial>
      <origin xyz="0 0 ${base_height / 2}" rpy="0 0 0"/>
      <mass value="5.0"/>
      <inertia ixx="0.02" ixy="0.0" ixz="0.0" iyy="0.03" iyz="0.0" izz="0.04"/>
    </inertial>
  </link>

  <joint name="base_footprint_joint" type="fixed">
    <parent link="base_footprint"/>
    <child link="base_link"/>
  </joint>

  <xacro:nav_diff_base_ros2_control robot_name="wpb_home"/>

  <link name="left_wheel_link">
    <visual>
      <origin xyz="0 0 0" rpy="${pi / 2} 0 0"/>
      <geometry>
        <cylinder radius="${wheel_radius}" length="${wheel_width}"/>
      </geometry>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="${pi / 2} 0 0"/>
      <geometry>
        <cylinder radius="${wheel_radius}" length="${wheel_width}"/>
      </geometry>
    </collision>
    <inertial>
      <origin xyz="0 0 0" rpy="${pi / 2} 0 0"/>
      <mass value="0.5"/>
      <inertia ixx="0.001" ixy="0.0" ixz="0.0" iyy="0.001" iyz="0.0" izz="0.001"/>
    </inertial>
  </link>

  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="left_wheel_link"/>
    <origin xyz="-0.13 0.17 0.04" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <dynamics damping="0.1" friction="0.1"/>
  </joint>

  <link name="right_wheel_link">
    <visual>
      <origin xyz="0 0 0" rpy="${pi / 2} 0 0"/>
      <geometry>
        <cylinder radius="${wheel_radius}" length="${wheel_width}"/>
      </geometry>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="${pi / 2} 0 0"/>
      <geometry>
        <cylinder radius="${wheel_radius}" length="${wheel_width}"/>
      </geometry>
    </collision>
    <inertial>
      <origin xyz="0 0 0" rpy="${pi / 2} 0 0"/>
      <mass value="0.5"/>
      <inertia ixx="0.001" ixy="0.0" ixz="0.0" iyy="0.001" iyz="0.0" izz="0.001"/>
    </inertial>
  </link>

  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="right_wheel_link"/>
    <origin xyz="-0.13 -0.17 0.04" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <dynamics damping="0.1" friction="0.1"/>
  </joint>

  <link name="caster_link">
    <visual>
      <geometry>
        <sphere radius="${caster_radius}"/>
      </geometry>
    </visual>
    <collision>
      <geometry>
        <sphere radius="${caster_radius}"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.0001" ixy="0.0" ixz="0.0" iyy="0.0001" iyz="0.0" izz="0.0001"/>
    </inertial>
  </link>

  <joint name="caster_joint" type="fixed">
    <parent link="base_link"/>
    <child link="caster_link"/>
    <origin xyz="0.13 0 0.02" rpy="0 0 0"/>
  </joint>

  <link name="laser_link">
    <visual>
      <geometry>
        <cylinder radius="0.02" length="0.04"/>
      </geometry>
    </visual>
  </link>

  <joint name="laser_joint" type="fixed">
    <parent link="base_link"/>
    <child link="laser_link"/>
    <origin xyz="0.12 0 0.17" rpy="0 0 0"/>
  </joint>
</robot>
```

Create `urdf/nav_diff_base.gazebo.xacro`:

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <gazebo>
    <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
      <parameters>$(find wpr_simulation2)/config/nav_diff_base_controllers.yaml</parameters>
    </plugin>
  </gazebo>

  <gazebo reference="laser_link">
    <sensor name="laser_link" type="gpu_lidar">
      <always_on>true</always_on>
      <update_rate>10</update_rate>
      <topic>/scan</topic>
      <gz_frame_id>laser_link</gz_frame_id>
      <ray>
        <scan>
          <horizontal>
            <samples>360</samples>
            <resolution>1</resolution>
            <min_angle>-3.14159265</min_angle>
            <max_angle>3.14159265</max_angle>
          </horizontal>
        </scan>
        <range>
          <min>0.12</min>
          <max>10.0</max>
          <resolution>0.01</resolution>
        </range>
      </ray>
      <visualize>true</visualize>
    </sensor>
  </gazebo>
</robot>
```

Create `urdf/nav_diff_base.ros2_control.xacro`:

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:macro name="nav_diff_base_ros2_control" params="robot_name">
    <ros2_control name="${robot_name}_hardware" type="system">
      <hardware>
        <plugin>gz_ros2_control/GazeboSimSystem</plugin>
      </hardware>

      <joint name="left_wheel_joint">
        <command_interface name="velocity">
          <param name="min">-10.0</param>
          <param name="max">10.0</param>
        </command_interface>
        <state_interface name="position"/>
        <state_interface name="velocity"/>
      </joint>

      <joint name="right_wheel_joint">
        <command_interface name="velocity">
          <param name="min">-10.0</param>
          <param name="max">10.0</param>
        </command_interface>
        <state_interface name="position"/>
        <state_interface name="velocity"/>
      </joint>
    </ros2_control>
  </xacro:macro>
</robot>
```

Create `config/nav_diff_base_controllers.yaml`:

```yaml
/**:
  controller_manager:
    ros__parameters:
      update_rate: 100

      joint_state_broadcaster:
        type: joint_state_broadcaster/JointStateBroadcaster

      diff_drive_base_controller:
        type: diff_drive_controller/DiffDriveController

  diff_drive_base_controller:
    ros__parameters:
      use_sim_time: true
      left_wheel_names: ["left_wheel_joint"]
      right_wheel_names: ["right_wheel_joint"]
      wheel_separation: 0.34
      wheel_radius: 0.05
      wheel_separation_multiplier: 1.0
      left_wheel_radius_multiplier: 1.0
      right_wheel_radius_multiplier: 1.0
      publish_rate: 50.0
      odom_frame_id: odom
      base_frame_id: base_footprint
      pose_covariance_diagonal: [0.001, 0.001, 0.001, 0.001, 0.001, 0.01]
      twist_covariance_diagonal: [0.001, 0.001, 0.001, 0.001, 0.001, 0.01]
      open_loop: false
      enable_odom_tf: true
      cmd_vel_timeout: 0.5
      use_stamped_vel: false
      preserve_turning_radius: true
      publish_cmd: true
      publish_wheel_data: true
      linear.x.has_velocity_limits: true
      linear.x.has_acceleration_limits: true
      linear.x.has_jerk_limits: false
      linear.x.max_velocity: 0.5
      linear.x.min_velocity: -0.3
      linear.x.max_acceleration: 0.8
      angular.z.has_velocity_limits: true
      angular.z.has_acceleration_limits: true
      angular.z.has_jerk_limits: false
      angular.z.max_velocity: 1.5
      angular.z.min_velocity: -1.5
      angular.z.max_acceleration: 2.0
      angular.z.min_acceleration: -2.0
```

- [ ] **Step 4: Run test to verify it passes**

Run:

```bash
python -m unittest /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_slam_stack_config.py
```

Expected:

- PASS for the asset-level contract checks

- [ ] **Step 5: Commit**

```bash
git -C /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2 add \
  test/test_slam_stack_config.py \
  urdf/nav_diff_base.urdf.xacro \
  urdf/nav_diff_base.gazebo.xacro \
  urdf/nav_diff_base.ros2_control.xacro \
  config/nav_diff_base_controllers.yaml
git -C /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2 commit -m "feat: add simplified navigation base assets"
```

### Task 2: Rewire the Spawn Launch to Use the New Base

**Files:**
- Modify: `launch/spawn_wpb_lidar.launch.py`
- Modify: `CMakeLists.txt`
- Modify: `package.xml`
- Test: `test/test_slam_stack_config.py`

- [ ] **Step 1: Write the failing test**

Keep the test file from Task 1, but make sure this launch-focused method is present exactly as written:

```python
def test_spawn_launch_uses_robot_description_and_controller_stack(self) -> None:
    launch_text = (LAUNCH_DIR / "spawn_wpb_lidar.launch.py").read_text()
    self.assertIn("-topic", launch_text)
    self.assertIn("robot_description", launch_text)
    self.assertIn("nav_diff_base.urdf.xacro", launch_text)
    self.assertIn("nav_diff_base_controllers.yaml", launch_text)
    self.assertIn("joint_state_broadcaster", launch_text)
    self.assertIn("diff_drive_base_controller", launch_text)
    self.assertIn("cmd_vel_unstamped:=/cmd_vel", launch_text)
    self.assertNotIn("wpb_home_lidar_gz.sdf", launch_text)
```

- [ ] **Step 2: Run test to verify it fails**

Run:

```bash
python -m unittest /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_slam_stack_config.py
```

Expected:

- FAIL because `spawn_wpb_lidar.launch.py` still uses `-file`, bridges Gazebo `/odom` and `/tf`, and does not spawn controllers

- [ ] **Step 3: Write minimal implementation**

Replace `launch/spawn_wpb_lidar.launch.py` with:

```python
#!/usr/bin/env python3

import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("wpr_simulation2")
    urdf_path = os.path.join(pkg_share, "urdf", "nav_diff_base.urdf.xacro")
    controllers_file = os.path.join(pkg_share, "config", "nav_diff_base_controllers.yaml")

    robot_description = xacro.process_file(urdf_path).toxml()

    pose_x = LaunchConfiguration("pose_x", default="-6.0")
    pose_y = LaunchConfiguration("pose_y", default="-0.5")
    pose_theta = LaunchConfiguration("pose_theta", default="0.0")

    robot_state_publisher_cmd = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": True},
        ],
    )

    spawn_robot_cmd = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", "wpb_home",
            "-x", pose_x,
            "-y", pose_y,
            "-Y", pose_theta,
            "-z", "0.10",
        ],
        output="screen",
    )

    bridge_cmd = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        ],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "120",
        ],
        output="screen",
    )

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_base_controller",
            "--controller-manager", "/controller_manager",
            "--param-file", controllers_file,
            "--controller-manager-timeout", "120",
            "--controller-ros-args", "--ros-args",
            "--controller-ros-args", "--remap",
            "--controller-ros-args", "~/cmd_vel_unstamped:=/cmd_vel",
        ],
        output="screen",
    )

    spawn_event = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot_cmd,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    controller_event = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner],
        )
    )

    return LaunchDescription([
        robot_state_publisher_cmd,
        spawn_robot_cmd,
        bridge_cmd,
        spawn_event,
        controller_event,
    ])
```

Update the install rule in `CMakeLists.txt`:

```cmake
install(DIRECTORY config launch demo_launch worlds models meshes rviz src msg maps urdf
  DESTINATION share/${PROJECT_NAME})
```

Update the dependency section in `package.xml`:

```xml
  <depend>xacro</depend>
  <depend>ros2_control</depend>
  <depend>gz_ros2_control</depend>
  <depend>diff_drive_controller</depend>
  <depend>joint_state_broadcaster</depend>
```

Place those with the other runtime dependencies instead of creating a second dependency block.

- [ ] **Step 4: Run test to verify it passes**

Run:

```bash
python -m unittest /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_slam_stack_config.py
```

Expected:

- PASS for the launch contract
- PASS for the controller config and URDF asset checks

- [ ] **Step 5: Commit**

```bash
git -C /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2 add \
  launch/spawn_wpb_lidar.launch.py \
  CMakeLists.txt \
  package.xml
git -C /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2 commit -m "feat: wire navigation base into spawn launch"
```

### Task 3: Run Package Tests, Build, and End-to-End Navigation Verification

**Files:**
- Test: `test/test_slam_stack_config.py`
- Test: `test/test_gz_worlds.py`

- [ ] **Step 1: Run the package regression tests**

Run:

```bash
python -m unittest \
  /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_slam_stack_config.py \
  /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_gz_worlds.py
```

Expected:

- PASS
- 0 failures

- [ ] **Step 2: Build the package**

Run:

```bash
colcon build --packages-select wpr_simulation2
```

Expected:

- `Finished <<< wpr_simulation2`
- no build errors

- [ ] **Step 3: Launch the full SLAM stack**

Run:

```bash
source /opt/ros/jazzy/setup.bash
source /home/xcj/work/Ros2Project/ros2_ws/install/setup.bash
ros2 launch wpr_simulation2 slam.launch.py
```

Expected:

- Gazebo opens the `robocup_home` world
- the robot spawns once
- `slam_toolbox` registers the lidar
- no repeated `jump back in time` warnings after stale Gazebo processes are closed

- [ ] **Step 4: Verify the live topic contract**

Run each of these in a clean terminal with the same sourced environment:

```bash
ros2 topic info /cmd_vel -v
timeout 3 ros2 topic echo /scan --once
timeout 3 ros2 topic echo /odom --once
timeout 3 ros2 run tf2_ros tf2_echo odom base_footprint
```

Expected:

- `/cmd_vel` shows a subscriber from the diff drive controller
- `/scan` prints one `sensor_msgs/msg/LaserScan`
- `/odom` prints changing position and twist fields
- `tf2_echo` prints a valid transform instead of waiting forever

- [ ] **Step 5: Verify motion and mapping behavior**

Run:

```bash
timeout 2 ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}" -r 10
timeout 2 ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.8}}" -r 10
```

Then optionally run:

```bash
ros2 run rqt_robot_steering rqt_robot_steering
```

Expected:

- the robot moves forward without tipping
- the robot rotates in place without pitching over
- RViz shows scan data accumulating into a usable map

- [ ] **Step 6: Commit**

```bash
git -C /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2 add \
  test/test_slam_stack_config.py \
  test/test_gz_worlds.py \
  launch/spawn_wpb_lidar.launch.py \
  urdf/nav_diff_base.urdf.xacro \
  urdf/nav_diff_base.gazebo.xacro \
  urdf/nav_diff_base.ros2_control.xacro \
  config/nav_diff_base_controllers.yaml \
  CMakeLists.txt \
  package.xml
git -C /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2 commit -m "feat: replace unstable base with navigation diff drive"
```
