# Navigation Spawn And Initial Pose Decoupling Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Keep Gazebo spawn and AMCL initialization aligned at the validated navigation pose by default while exposing separate parameters for each.

**Architecture:** `navigation.launch.py` will expose one pose triplet for Gazebo spawn and another for AMCL initialization. Both groups will default to the same already-validated in-map pose so Gazebo and RViz match out of the box, while still remaining independently configurable.

**Tech Stack:** ROS 2 Jazzy launch files, Python `unittest`, Gazebo Harmonic, Nav2 AMCL

---

## File Structure

**Modify**

- `launch/navigation.launch.py`
  Responsibility: declare separate spawn and initial pose arguments and wire them to the correct downstream launch/node consumers.
- `test/test_slam_stack_config.py`
  Responsibility: lock in the decoupled argument contract and the validated aligned default pose.

**Leave Unchanged**

- `launch/robocup_home.launch.py`
  Responsibility: continue accepting only spawn pose arguments for Gazebo.
- `src/initial_pose_publisher.py`
  Responsibility: continue publishing `/initialpose` from explicit initial pose parameters.

### Task 1: Lock In The Launch Contract With Tests

**Files:**
- Modify: `test/test_slam_stack_config.py`
- Test: `test/test_slam_stack_config.py`

- [ ] **Step 1: Write the failing test**

Update the `navigation.launch.py` assertions so they require:

- `spawn_pose_x`, `spawn_pose_y`, `spawn_pose_theta`
- `initial_pose_x`, `initial_pose_y`, `initial_pose_yaw`
- default spawn values `5.425`, `0.811`, `0.0`
- spawn arguments passed only to `robocup_home.launch.py`
- initial pose arguments passed only to `initial_pose_publisher.py`

- [ ] **Step 2: Run test to verify it fails**

Run:

```bash
python -m unittest /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_slam_stack_config.py
```

Expected:

- FAIL because `navigation.launch.py` still reuses `pose_x`, `pose_y`, `pose_theta` for both consumers

### Task 2: Implement Minimal Launch Decoupling

**Files:**
- Modify: `launch/navigation.launch.py`
- Test: `test/test_slam_stack_config.py`

- [ ] **Step 1: Write minimal implementation**

Change `navigation.launch.py` so:

- Gazebo spawn defaults to `spawn_pose_x=5.425`, `spawn_pose_y=0.811`, `spawn_pose_theta=0.0`
- AMCL defaults to `initial_pose_x=5.425`, `initial_pose_y=0.811`, `initial_pose_yaw=0.0`
- AMCL uses separate `initial_pose_x`, `initial_pose_y`, `initial_pose_yaw`
- `robocup_home.launch.py` receives only the spawn arguments
- `initial_pose_publisher.py` receives only the initial pose arguments

- [ ] **Step 2: Run test to verify it passes**

Run:

```bash
python -m unittest /home/xcj/work/Ros2Project/ros2_ws/src/wpr_simulation2/test/test_slam_stack_config.py
```

Expected:

- PASS with all checks green

### Task 3: Verify Runtime Behavior

**Files:**
- Modify: none
- Test: launch/runtime behavior

- [ ] **Step 1: Rebuild package**

Run:

```bash
cd /home/xcj/work/Ros2Project/ros2_ws
colcon build --packages-select wpr_simulation2
```

Expected:

- Build completes successfully with exit code 0

- [ ] **Step 2: Launch navigation stack**

Run:

```bash
cd /home/xcj/work/Ros2Project/ros2_ws
source /opt/ros/jazzy/setup.bash
source /home/xcj/work/Ros2Project/ros2_ws/install/setup.bash
ros2 launch wpr_simulation2 navigation.launch.py
```

Expected:

- Gazebo robot appears at the validated aligned pose near `(5.425, 0.811)`
- Nav2 actions become active
- initial localization comes from AMCL initial pose instead of forcing Gazebo spawn into the map center

- [ ] **Step 3: Verify goal acceptance**

Run:

```bash
source /opt/ros/jazzy/setup.bash
source /home/xcj/work/Ros2Project/ros2_ws/install/setup.bash
ros2 action list
```

Expected:

- `/navigate_to_pose`
- `/navigate_through_poses`
