# Navigation Spawn And Initial Pose Decoupling Design

## Goal

Keep the robot visually spawning in the expected Gazebo world location for `navigation.launch.py` while allowing Nav2 and AMCL to initialize from a separate, map-frame pose that is valid for the saved navigation map.

## Problem

`navigation.launch.py` currently reuses one pose triplet for two different concepts:

- Gazebo world spawn pose
- AMCL initial pose in the navigation map frame

That coupling forced the previous fix to move the Gazebo robot into the map interior so Nav2 could plan, which made the Gazebo scene and RViz map appear mismatched.

## Chosen Design

Split the launch interface into two pose groups:

- `spawn_pose_x`, `spawn_pose_y`, `spawn_pose_theta`
  Used only for Gazebo world spawning through `robocup_home.launch.py`
- `initial_pose_x`, `initial_pose_y`, `initial_pose_yaw`
  Used only for `/initialpose` publication through `initial_pose_publisher.py`

Default behavior for `navigation.launch.py`:

- Spawn the robot at the current validated free-space pose `(5.425, 0.811, 0.0)`
- Use the same validated free-space pose as the AMCL initial pose by default
- Keep the two parameter groups independent so future tuning does not require re-coupling Gazebo spawn and map initialization

## Scope

In scope:

- `launch/navigation.launch.py`
- `launch/robocup_home.launch.py` launch contract validation
- `src/initial_pose_publisher.py` parameter wiring validation
- regression tests for the decoupled launch arguments

Out of scope:

- changing `slam.launch.py`
- rebuilding the saved map
- changing map origin semantics
- cleaning unrelated Gazebo warning noise

## Testing

- Update the unit test suite so `navigation.launch.py` must expose separate spawn and initial pose arguments.
- Verify the updated test fails before implementation.
- Re-run the unit test suite after implementation.
- Rebuild `wpr_simulation2`.
- Run `navigation.launch.py` and verify:
  - Gazebo spawn remains at the validated in-map free-space pose
  - Nav2 actions become active
  - a goal is accepted instead of failing from an out-of-bounds start
