# EnvTest Scene Port Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Port the five Isaac Lab `EnvTest` layouts into `wpr_simulation2` as `Scene0` through `Scene4`, and let both `slam.launch.py` and `navigation.launch.py` switch scenes through a unified `scene:=SceneN` launch argument that defaults to `Scene0`.

**Architecture:** Keep the existing Gazebo Harmonic + ROS 2 Jazzy stack intact and replace only the world content and world selection logic. The world launcher will resolve `worlds/<scene>.world`, SLAM will pass the selected scene through unchanged, and navigation will additionally resolve `maps/<scene>.yaml` so each scene owns its own saved map.

**Tech Stack:** ROS 2 Jazzy, Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`), SDF world files, Python `unittest`, `colcon`, Nav2, `slam_toolbox`

---

## File Structure

**Create**

- `worlds/Scene0.world`
  Responsibility: Gazebo Harmonic corridor world with walls only, no obstacles.
- `worlds/Scene1.world`
  Responsibility: same corridor world plus the left low obstacle.
- `worlds/Scene2.world`
  Responsibility: same corridor world plus both low obstacles.
- `worlds/Scene3.world`
  Responsibility: same corridor world plus left low and right high obstacles.
- `worlds/Scene4.world`
  Responsibility: same corridor world plus left high, right high, and support box.
- `docs/superpowers/plans/2026-05-02-envtest-scene-port.md`
  Responsibility: this implementation plan.

**Modify**

- `launch/robocup_home.launch.py`
  Responsibility: accept `scene`, default to `Scene0`, and resolve the selected `.world` file while preserving robot spawn arguments.
- `launch/slam.launch.py`
  Responsibility: expose `scene`, default to `Scene0`, and pass it to the world launcher.
- `launch/navigation.launch.py`
  Responsibility: expose `scene`, default to `Scene0`, pass it to the world launcher, and resolve the selected scene map.
- `README.md`
  Responsibility: document scene switching, per-scene map save names, and the build/save/navigation flow.
- `test/test_gz_worlds.py`
  Responsibility: verify the new scene worlds exist and contain the required Harmonic plugins.
- `test/test_slam_stack_config.py`
  Responsibility: verify `scene` launch arguments and map/world resolution logic.

**Leave Unchanged**

- `launch/spawn_wpb_lidar.launch.py`
- `launch/spawn_objects.launch.py`
- `urdf/`
- `config/nav2_params.yaml`
- `maps/robocup_home.yaml`

Those files should continue to work once the selected world and selected map path are swapped at the top-level launch layer.

## Task 1: Add Failing Tests for Scene Switching

**Files:**
- Modify: `test/test_gz_worlds.py`
- Modify: `test/test_slam_stack_config.py`
- Test: `test/test_gz_worlds.py`
- Test: `test/test_slam_stack_config.py`

- [ ] **Step 1: Write the failing launch/config assertions**

Add these tests to `test/test_slam_stack_config.py`:

```python
    def test_slam_launch_exposes_scene_argument_with_scene0_default(self) -> None:
        launch_text = self.read_asset("launch/slam.launch.py")
        self.assert_contains_all(
            launch_text,
            (
                "scene = LaunchConfiguration('scene', default='Scene0')",
                "DeclareLaunchArgument('scene', default_value='Scene0')",
                "'scene': scene",
            ),
        )

    def test_navigation_launch_exposes_scene_argument_and_scene_specific_map(self) -> None:
        launch_text = self.read_asset("launch/navigation.launch.py")
        self.assert_contains_all(
            launch_text,
            (
                "scene = LaunchConfiguration('scene', default='Scene0')",
                "DeclareLaunchArgument('scene', default_value='Scene0')",
                "scene_name = scene.perform(context)",
                "f'{scene_name}.yaml'",
                "raise FileNotFoundError(",
                "'scene': scene",
            ),
        )

    def test_world_launcher_resolves_scene_world_files(self) -> None:
        launch_text = self.read_asset("launch/robocup_home.launch.py")
        self.assert_contains_all(
            launch_text,
            (
                "scene = LaunchConfiguration('scene', default='Scene0')",
                "DeclareLaunchArgument('scene', default_value='Scene0')",
                "scene_name = LaunchConfiguration('scene').perform(context)",
                "f'{scene_name}.world'",
                "OpaqueFunction(",
            ),
        )
```

Add these tests to `test/test_gz_worlds.py`:

```python
def _corridor_link_names(world_name: str) -> set[str]:
    world = _world_root(world_name)
    assert world is not None
    model = world.find("./model[@name='EnvTestCorridor']")
    assert model is not None
    return {link.attrib.get("name", "") for link in model.findall("link")}

class GazeboWorldConfigTest(unittest.TestCase):
    def test_envtest_worlds_exist(self) -> None:
        for world_name in ("Scene0.world", "Scene1.world", "Scene2.world", "Scene3.world", "Scene4.world"):
            with self.subTest(world=world_name):
                self.assertTrue((WORLDS_DIR / world_name).is_file())

    def test_envtest_worlds_include_required_harmonic_plugins(self) -> None:
        expected_plugins = {
            ("gz::sim::systems::Physics", "gz-sim-physics-system"),
            ("gz::sim::systems::SceneBroadcaster", "gz-sim-scene-broadcaster-system"),
            ("gz::sim::systems::Sensors", "gz-sim-sensors-system"),
        }
        for world_name in ("Scene0.world", "Scene1.world", "Scene2.world", "Scene3.world", "Scene4.world"):
            with self.subTest(world=world_name):
                plugins = _plugins(world_name)
                for expected in expected_plugins:
                    self.assertIn(expected, plugins)

    def test_envtest_world_layouts_match_expected_obstacle_sets(self) -> None:
        expected_links = {
            "Scene0.world": {"left_wall", "right_wall"},
            "Scene1.world": {"left_wall", "right_wall", "left_low_obstacle"},
            "Scene2.world": {"left_wall", "right_wall", "left_low_obstacle", "right_low_obstacle"},
            "Scene3.world": {"left_wall", "right_wall", "left_low_obstacle", "right_high_obstacle"},
            "Scene4.world": {"left_wall", "right_wall", "left_high_obstacle", "right_high_obstacle", "support_box"},
        }
        for world_name, expected in expected_links.items():
            with self.subTest(world=world_name):
                self.assertEqual(_corridor_link_names(world_name), expected)
```

- [ ] **Step 2: Run the tests to verify they fail**

Run:

```bash
python -m unittest /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_slam_stack_config.py
python -m unittest /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_gz_worlds.py
```

Expected:

- `test_slam_stack_config.py` fails because `scene` is not exposed yet
- `test_gz_worlds.py` fails because `Scene0.world` through `Scene4.world` do not exist yet

- [ ] **Step 3: Commit the failing tests**

Run:

```bash
git add test/test_slam_stack_config.py test/test_gz_worlds.py
git commit -m "test: add EnvTest scene switching coverage"
```

## Task 2: Create `Scene0` Through `Scene4` Gazebo Worlds

**Files:**
- Create: `worlds/Scene0.world`
- Create: `worlds/Scene1.world`
- Create: `worlds/Scene2.world`
- Create: `worlds/Scene3.world`
- Create: `worlds/Scene4.world`
- Test: `test/test_gz_worlds.py`

- [ ] **Step 1: Create the base corridor world as `Scene0.world`**

Write `worlds/Scene0.world` with this structure:

```xml
<sdf version='1.8'>
  <world name='Scene0'>
    <model name='ground_plane'>
      <static>1</static>
      <link name='link'>
        <collision name='collision'>
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
        </collision>
        <visual name='visual'>
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
        </visual>
      </link>
    </model>

    <model name='EnvTestCorridor'>
      <static>1</static>

      <link name='left_wall'>
        <collision name='left_wall_collision'>
          <geometry>
            <box><size>12.0 0.2 1.0</size></box>
          </geometry>
          <pose>0 0 0.5 0 0 0</pose>
        </collision>
        <visual name='left_wall_visual'>
          <geometry>
            <box><size>12.0 0.2 1.0</size></box>
          </geometry>
          <pose>0 0 0.5 0 0 0</pose>
        </visual>
        <pose>3.0 1.6 0 0 0 0</pose>
      </link>

      <link name='right_wall'>
        <collision name='right_wall_collision'>
          <geometry>
            <box><size>12.0 0.2 1.0</size></box>
          </geometry>
          <pose>0 0 0.5 0 0 0</pose>
        </collision>
        <visual name='right_wall_visual'>
          <geometry>
            <box><size>12.0 0.2 1.0</size></box>
          </geometry>
          <pose>0 0 0.5 0 0 0</pose>
        </visual>
        <pose>3.0 -1.6 0 0 0 0</pose>
      </link>
    </model>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
  </world>
</sdf>
```

- [ ] **Step 2: Create `Scene1.world` with the left low obstacle**

Copy `Scene0.world` to `Scene1.world`, change `<world name='Scene0'>` to `<world name='Scene1'>`, and add this link inside `EnvTestCorridor`:

```xml
      <link name='left_low_obstacle'>
        <collision name='left_low_obstacle_collision'>
          <geometry>
            <box><size>2.0 1.5 0.3</size></box>
          </geometry>
          <pose>0 0 0.15 0 0 0</pose>
        </collision>
        <visual name='left_low_obstacle_visual'>
          <geometry>
            <box><size>2.0 1.5 0.3</size></box>
          </geometry>
          <pose>0 0 0.15 0 0 0</pose>
        </visual>
        <pose>3.0 0.75 0 0 0 0</pose>
      </link>
```

- [ ] **Step 3: Create `Scene2.world` with both low obstacles**

Copy `Scene1.world` to `Scene2.world`, change `<world name='Scene1'>` to `<world name='Scene2'>`, and add this link:

```xml
      <link name='right_low_obstacle'>
        <collision name='right_low_obstacle_collision'>
          <geometry>
            <box><size>2.0 1.5 0.3</size></box>
          </geometry>
          <pose>0 0 0.15 0 0 0</pose>
        </collision>
        <visual name='right_low_obstacle_visual'>
          <geometry>
            <box><size>2.0 1.5 0.3</size></box>
          </geometry>
          <pose>0 0 0.15 0 0 0</pose>
        </visual>
        <pose>3.0 -0.75 0 0 0 0</pose>
      </link>
```

- [ ] **Step 4: Create `Scene3.world` with left low and right high**

Copy `Scene1.world` to `Scene3.world`, change `<world name='Scene1'>` to `<world name='Scene3'>`, and add this link:

```xml
      <link name='right_high_obstacle'>
        <collision name='right_high_obstacle_collision'>
          <geometry>
            <box><size>2.0 1.5 0.5</size></box>
          </geometry>
          <pose>0 0 0.25 0 0 0</pose>
        </collision>
        <visual name='right_high_obstacle_visual'>
          <geometry>
            <box><size>2.0 1.5 0.5</size></box>
          </geometry>
          <pose>0 0 0.25 0 0 0</pose>
        </visual>
        <pose>3.0 -0.75 0 0 0 0</pose>
      </link>
```

- [ ] **Step 5: Create `Scene4.world` with both high obstacles and support box**

Copy `Scene0.world` to `Scene4.world`, change `<world name='Scene0'>` to `<world name='Scene4'>`, and add these links:

```xml
      <link name='left_high_obstacle'>
        <collision name='left_high_obstacle_collision'>
          <geometry>
            <box><size>2.0 1.5 0.5</size></box>
          </geometry>
          <pose>0 0 0.25 0 0 0</pose>
        </collision>
        <visual name='left_high_obstacle_visual'>
          <geometry>
            <box><size>2.0 1.5 0.5</size></box>
          </geometry>
          <pose>0 0 0.25 0 0 0</pose>
        </visual>
        <pose>3.0 0.75 0 0 0 0</pose>
      </link>

      <link name='right_high_obstacle'>
        <collision name='right_high_obstacle_collision'>
          <geometry>
            <box><size>2.0 1.5 0.5</size></box>
          </geometry>
          <pose>0 0 0.25 0 0 0</pose>
        </collision>
        <visual name='right_high_obstacle_visual'>
          <geometry>
            <box><size>2.0 1.5 0.5</size></box>
          </geometry>
          <pose>0 0 0.25 0 0 0</pose>
        </visual>
        <pose>3.0 -0.75 0 0 0 0</pose>
      </link>

      <link name='support_box'>
        <collision name='support_box_collision'>
          <geometry>
            <box><size>0.6 0.8 0.2</size></box>
          </geometry>
          <pose>0 0 0.1 0 0 0</pose>
        </collision>
        <visual name='support_box_visual'>
          <geometry>
            <box><size>0.6 0.8 0.2</size></box>
          </geometry>
          <pose>0 0 0.1 0 0 0</pose>
        </visual>
        <pose>1.0 0.0 0 0 0 0</pose>
      </link>
```

- [ ] **Step 6: Run world tests to verify they pass**

Run:

```bash
python -m unittest /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_gz_worlds.py
```

Expected:

- PASS
- all five `SceneN.world` files detected
- all five worlds contain the required Harmonic plugins

- [ ] **Step 7: Commit the world files**

Run:

```bash
git add worlds/Scene0.world worlds/Scene1.world worlds/Scene2.world worlds/Scene3.world worlds/Scene4.world test/test_gz_worlds.py
git commit -m "feat: add EnvTest Gazebo scene worlds"
```

## Task 3: Wire `scene:=SceneN` Into SLAM and Navigation

**Files:**
- Modify: `launch/robocup_home.launch.py`
- Modify: `launch/slam.launch.py`
- Modify: `launch/navigation.launch.py`
- Modify: `test/test_slam_stack_config.py`
- Test: `test/test_slam_stack_config.py`
- Test: launch smoke runs

- [ ] **Step 1: Update the shared world launcher**

Change `launch/robocup_home.launch.py` to declare and resolve `scene`:

```python
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration

def _build_world_actions(context, *, launch_file_dir: str, pkg_share: str):
    scene_name = LaunchConfiguration('scene').perform(context)
    pose_x = LaunchConfiguration('pose_x')
    pose_y = LaunchConfiguration('pose_y')
    pose_theta = LaunchConfiguration('pose_theta')
    world = os.path.join(pkg_share, 'worlds', f'{scene_name}.world')
    if not os.path.isfile(world):
        raise FileNotFoundError(f'missing Gazebo world for scene {scene_name}: {world}')

    gz_sim_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r ', world],
            'on_exit_shutdown': 'true',
        }.items()
    )

    spawn_robot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'spawn_wpb_lidar.launch.py')
        ),
        launch_arguments={
            'pose_x': pose_x,
            'pose_y': pose_y,
            'pose_theta': pose_theta,
        }.items()
    )

    return [gz_sim_cmd, spawn_robot_cmd]


def generate_launch_description():
    launch_file_dir = os.path.join(get_package_share_directory('wpr_simulation2'), 'launch')
    pkg_share = get_package_share_directory('wpr_simulation2')
    scene = LaunchConfiguration('scene', default='Scene0')
    spawn_objects = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'spawn_objects.launch.py')
        )
    )
```

The resulting launch file must still declare:

```python
DeclareLaunchArgument('scene', default_value='Scene0')
DeclareLaunchArgument('pose_x', default_value='-4.7')
DeclareLaunchArgument('pose_y', default_value='-0.5')
DeclareLaunchArgument('pose_theta', default_value='0.0')
```

and add the scene-resolving helper through:

```python
ld.add_action(
    OpaqueFunction(
        function=_build_world_actions,
        kwargs={'launch_file_dir': launch_file_dir, 'pkg_share': pkg_share},
    )
)
```

- [ ] **Step 2: Update `slam.launch.py` to forward `scene`**

Add:

```python
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

scene = LaunchConfiguration('scene', default='Scene0')
```

and pass the argument through:

```python
    gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'robocup_home.launch.py')
        ),
        launch_arguments={
            'scene': scene,
        }.items(),
    )
```

Then declare:

```python
ld.add_action(DeclareLaunchArgument('scene', default_value='Scene0'))
```

- [ ] **Step 3: Update `navigation.launch.py` to resolve the scene map**

Add:

```python
scene = LaunchConfiguration('scene', default='Scene0')
```

Pass it through to the world launcher:

```python
        launch_arguments={
            'scene': scene,
            'pose_x': spawn_pose_x,
            'pose_y': spawn_pose_y,
            'pose_theta': spawn_pose_theta,
        }.items(),
```

Replace the hard-coded `robocup_home.yaml` with a helper that resolves the selected scene map and fails clearly when it is missing:

```python
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction


def _build_navigation_actions(context, *, nav2_launch_dir: str, nav_param_file: str):
    scene = LaunchConfiguration('scene')
    use_sim_time = LaunchConfiguration('use_sim_time')
    scene_name = scene.perform(context)
    map_file = os.path.join(
        get_package_share_directory('wpr_simulation2'),
        'maps',
        f'{scene_name}.yaml'
    )
    if not os.path.isfile(map_file):
        raise FileNotFoundError(
            f'missing navigation map for scene {scene_name}: {map_file}. '
            f'Run slam.launch.py scene:={scene_name} and save the map first.'
        )

    return [
        TimerAction(
            period=2.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([nav2_launch_dir, '/bringup_launch.py']),
                    launch_arguments={
                        'map': map_file,
                        'use_sim_time': use_sim_time,
                        'params_file': nav_param_file,
                    }.items(),
                )
            ],
        )
    ]
```

Declare:

```python
ld.add_action(DeclareLaunchArgument('scene', default_value='Scene0'))
```

and replace the old `navigation_cmd` action with:

```python
ld.add_action(
    OpaqueFunction(
        function=_build_navigation_actions,
        kwargs={'nav2_launch_dir': nav2_launch_dir, 'nav_param_file': nav_param_file},
    )
)
```

- [ ] **Step 4: Run the launch/config test suite**

Run:

```bash
python -m unittest /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_slam_stack_config.py
```

Expected:

- PASS
- scene defaults resolve to `Scene0`
- navigation scene map path resolves to `Scene0.yaml`

- [ ] **Step 5: Run a SLAM smoke launch for `Scene0`**

Run:

```bash
source /opt/ros/jazzy/setup.bash
source /home/xcj/work/Ros2Project/ros2_ws/install/setup.bash
ros2 launch wpr_simulation2 slam.launch.py scene:=Scene0
```

Expected:

- Gazebo opens `Scene0.world`
- robot spawns inside the corridor
- `/scan`, `/odom`, `/clock` are active

- [ ] **Step 6: Commit the launch wiring**

Run:

```bash
git add launch/robocup_home.launch.py launch/slam.launch.py launch/navigation.launch.py test/test_slam_stack_config.py
git commit -m "feat: add unified SceneN launch selection"
```

## Task 4: Document Per-Scene Mapping and Navigation

**Files:**
- Modify: `README.md`
- Test: manual command review

- [ ] **Step 1: Add the scene-switching commands to the README**

Add a section equivalent to:

````md
## Scene 切换

当前支持 5 个场景：

- `Scene0`
- `Scene1`
- `Scene2`
- `Scene3`
- `Scene4`

默认场景是 `Scene0`。

建图：

```bash
ros2 launch wpr_simulation2 slam.launch.py scene:=Scene0
```

导航：

```bash
ros2 launch wpr_simulation2 navigation.launch.py scene:=Scene0
```
````

- [ ] **Step 2: Add the scene-specific map save rules**

Document the required save commands explicitly:

````md
保存 `Scene3` 地图：

```bash
ros2 run nav2_map_server map_saver_cli -f /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/maps/Scene3
```

保存后重新编译：

```bash
cd /home/xcj/work/Ros2Project/ros2_ws
colcon build --packages-select wpr_simulation2
```
````

- [ ] **Step 3: Review the README commands for consistency**

Verify the README only uses:

- `scene:=Scene0` through `scene:=Scene4`
- `maps/SceneN`
- default `Scene0`

Expected:

- no references remain that imply `navigation.launch.py` still reads only `robocup_home.yaml`

- [ ] **Step 4: Commit the documentation update**

Run:

```bash
git add README.md
git commit -m "docs: document SceneN mapping and navigation flow"
```

## Task 5: End-to-End Verification for `Scene0` and `Scene4`

**Files:**
- Test only

- [ ] **Step 1: Build the package**

Run:

```bash
cd /home/xcj/work/Ros2Project/ros2_ws
colcon build --packages-select wpr_simulation2
source /opt/ros/jazzy/setup.bash
source /home/xcj/work/Ros2Project/ros2_ws/install/setup.bash
```

Expected:

- build succeeds with exit code `0`

- [ ] **Step 2: Verify `Scene0` spawn and topics**

Run:

```bash
ros2 launch wpr_simulation2 slam.launch.py scene:=Scene0
```

Then confirm:

```bash
ros2 topic info /scan
ros2 topic info /odom
ros2 topic info /clock
```

Expected:

- each topic has publishers
- robot is visually inside the `Scene0` corridor

- [ ] **Step 3: Save a `Scene0` map**

Run:

```bash
ros2 run nav2_map_server map_saver_cli -f /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/maps/Scene0
```

Expected:

- `maps/Scene0.yaml` and `maps/Scene0.pgm` are created or updated

- [ ] **Step 4: Verify `Scene0` navigation**

Rebuild, then run:

```bash
ros2 launch wpr_simulation2 navigation.launch.py scene:=Scene0
```

Expected:

- navigation reads `Scene0.yaml`
- RViz can set or auto-seed an initial pose
- Nav2 accepts an in-corridor goal

- [ ] **Step 5: Repeat the same flow for `Scene4`**

Run:

```bash
ros2 launch wpr_simulation2 slam.launch.py scene:=Scene4
ros2 run nav2_map_server map_saver_cli -f /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/maps/Scene4
cd /home/xcj/work/Ros2Project/ros2_ws
colcon build --packages-select wpr_simulation2
source /opt/ros/jazzy/setup.bash
source /home/xcj/work/Ros2Project/ros2_ws/install/setup.bash
ros2 launch wpr_simulation2 navigation.launch.py scene:=Scene4
```

Expected:

- `Scene4` renders both high obstacles and the support box
- `Scene4.yaml` is used during navigation
- Nav2 reaches an in-scene goal

- [ ] **Step 6: Final verification sweep**

Run:

```bash
python -m unittest discover -s /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test
cd /home/xcj/work/Ros2Project/ros2_ws
colcon build --packages-select wpr_simulation2
```

Expected:

- all unit tests pass
- package builds cleanly

- [ ] **Step 7: Commit the verified scene port**

Run:

```bash
git add worlds launch README.md test maps/Scene0.yaml maps/Scene0.pgm maps/Scene4.yaml maps/Scene4.pgm
git commit -m "feat: port EnvTest scenes into Gazebo Scene0-Scene4"
```

## Self-Review

- Spec coverage: the plan includes scene worlds, unified `scene` launch wiring, explicit scene layouts, scene-specific map resolution, clear missing-map failure behavior, README updates, and end-to-end checks for `Scene0` and `Scene4`
- Placeholder scan: the previous vague world/map resolution notes have been replaced with concrete `OpaqueFunction` helper code and exact test assertions
- Type consistency: launch argument names are consistently `scene`, `pose_x`, `pose_y`, `pose_theta`, `spawn_pose_x`, `spawn_pose_y`, `spawn_pose_theta`, and navigation maps are consistently `maps/<scene>.yaml`
