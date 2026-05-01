# Navigation Base Replacement Design

## Goal

Replace the current unstable `wpb_home` drive base in `wpr_simulation2` with a simpler and more stable differential-drive base while preserving the existing SLAM and navigation-facing interfaces.

The replacement must keep these external behaviors stable:

- `ros2 launch wpr_simulation2 slam.launch.py`
- `/cmd_vel`
- `/scan`
- `/odom`
- `/tf`
- existing room world and object spawning flow

This work is explicitly scoped to mapping and navigation. Kinect, arm, and other complex sensors are out of scope for this replacement.

## Problem Statement

The current robot can now publish scan and odometry, but the drive base remains physically unstable in Gazebo Harmonic. The robot tends to pitch and does not provide a reliable foundation for teleoperation, mapping, or navigation.

Continuing to patch the existing `wpb_home` base would preserve legacy geometry, but it carries high risk because:

- the current model mixes legacy complexity with Harmonic-specific compatibility issues
- drive behavior has already required several rounds of model and plugin changes
- future robot variants need a reusable, simple base template rather than one heavily tied to the current mesh model

For mapping and navigation, a plain, stable base is more valuable than visual fidelity.

## Chosen Approach

Use a new simplified differential-drive base inside `wpr_simulation2`, borrowing the geometric simplicity of `/home/xcj/Desktop/test/diff_bot`, but integrate it into the current package and launch stack instead of importing that package directly.

The replacement will:

- keep `wpr_simulation2` as the package entry point
- keep the existing world and spawned furniture
- keep the current SLAM launch entrypoints
- keep the ROS topic contract unchanged
- swap only the mobile base implementation

## Alternatives Considered

### 1. Keep repairing the current `wpb_home` base

Pros:

- minimal visible model change
- fewer launch-level changes

Cons:

- highest technical risk
- existing instability suggests deeper modeling issues
- poor foundation for future robot variants

Rejected because the user’s priority is working mapping and navigation, not preserving the old base model.

### 2. Import `/home/xcj/Desktop/test/diff_bot` as a separate package

Pros:

- working reference already exists
- clean, simple model and control stack

Cons:

- would split ownership across packages
- would require adapting launch files, resource paths, and topic wiring across package boundaries
- less convenient for future reuse inside `wpr_simulation2`

Rejected because we want one coherent package-level framework in `wpr_simulation2`.

### 3. Build a new simplified base inside `wpr_simulation2`

Pros:

- preserves current package API
- easiest to keep topic and launch compatibility
- best long-term base template for future robot variants

Cons:

- requires replacing the current spawn/model internals
- requires revalidating SLAM launch end-to-end

Selected because it balances reliability, reuse, and compatibility.

## Target Architecture

### Base Model

Introduce a new simplified mobile base model for navigation use:

- rectangular chassis
- two drive wheels
- one rear caster or support sphere
- one 2D lidar

The model should be intentionally minimal and physically stable. Decorative meshes are optional and should not influence collisions or dynamics.

### Control Stack

Use a standard differential-drive control path suitable for navigation:

- stable wheel joints
- `/cmd_vel` input
- `/odom` output
- `odom -> base_footprint` transform output

The implementation will use:

- `gz_ros2_control` for Gazebo integration
- `ros2_control` joint interfaces for the wheels
- standard `diff_drive_controller` for differential drive behavior

It will not depend on a custom velocity controller and it will not continue using the current unstable legacy base drive path.

### Sensor Stack

Preserve a single 2D lidar for mapping:

- publish `/scan`
- compatible with `slam_toolbox`
- mounted on the simplified base with a stable laser frame

Other sensors are deferred.

### Launch Compatibility

The following launches remain the public entrypoints:

- `robocup_home.launch.py`
- `slam.launch.py`

Internally they may switch to the new base model and new spawn logic, but external usage should remain unchanged.

### World Compatibility

No intentional behavior change to:

- `robocup_home.world`
- `spawn_objects.launch.py`
- furniture / scene layout

The robot should still spawn into the same room and operate in the same environment.

## File-Level Design

Expected changes are:

- replace or retire the current navigation robot spawn target
- add a simplified navigation-focused model under `models/`
- update the robot spawn launch to use the simplified base
- update bridges or controllers so `/cmd_vel`, `/odom`, `/tf`, and `/scan` remain stable
- adjust tests so they validate the new navigation base instead of the legacy `wpb_home` geometry assumptions

Likely touched areas:

- `launch/spawn_wpb_lidar.launch.py`
- `launch/slam.launch.py` only if required for control stack integration
- `models/` for the simplified base
- `config/` for controller configuration
- `test/` for world, model, and launch contract checks

## Interface Contract

These interfaces are compatibility-critical and must remain unchanged:

- `/cmd_vel` as motion command input
- `/scan` as lidar output
- `/odom` as odometry output
- `/tf` containing at least the transforms required by SLAM
- `slam.launch.py` as the mapping launch entrypoint

Expected TF chain for mapping:

- `map -> odom` from `slam_toolbox`
- `odom -> base_footprint` from the drive base / controller path
- sensor frame transforms from robot state publishing

## Error Handling and Failure Modes

Primary risks:

- base remains physically unstable
- odometry publishes but motion is still negligible
- TF exists but frame relationships are incomplete for SLAM
- launch graph works only after manual cleanup of stale Gazebo processes

Mitigations:

- use the simplest possible chassis and collision geometry
- verify motion first before validating SLAM
- verify Gazebo topics and ROS topics independently
- keep world plugin checks in tests
- use explicit end-to-end verification commands before declaring success

## Testing Strategy

### Automated checks

Preserve or update tests so they verify:

- required world system plugins are present
- the new navigation base model exists
- the spawn launch references the new base
- the lidar topic configuration remains valid
- the SLAM launch still references the expected online sync path

### Runtime verification

Verification order:

1. robot spawns in `robocup_home`
2. `rqt_robot_steering` or `ros2 topic pub /cmd_vel` causes obvious forward and rotational motion
3. `/odom` reports changing position and velocity
4. `tf2_echo odom base_footprint` resolves
5. `slam_toolbox` registers the lidar and does not stall waiting for base motion
6. the robot can be used for map building in RViz

## Acceptance Criteria

This design is complete when all of the following are true:

- the robot no longer tips or rocks excessively during normal teleoperation
- `rqt_robot_steering` can clearly move the robot in simulation
- `/scan`, `/odom`, and required TF are present and stable
- `ros2 launch wpr_simulation2 slam.launch.py` starts a usable mapping session
- the implementation keeps the existing top-level package and launch workflow
- the simplified base becomes the preferred template for future robot variants in this package

## Out of Scope

This replacement does not attempt to preserve:

- the exact old `wpb_home` visual shape
- Kinect behavior
- arm/manipulator behavior
- legacy mesh-driven physical fidelity
- multi-robot abstraction beyond keeping the codebase ready for future variants

## Implementation Notes

The implementation should prefer a stable navigation foundation over visual continuity. If preserving a legacy model detail conflicts with control stability or SLAM usability, stability wins.
