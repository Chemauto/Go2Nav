# EnvTest Scene Port Design

Date: 2026-05-02

## Context

`wpr_simulation2` currently launches a fixed Gazebo world, `robocup_home.world`, through `launch/robocup_home.launch.py`. Both `slam.launch.py` and `navigation.launch.py` depend on that world entrypoint.

The user wants to keep the existing ROS 2 + Gazebo + SLAM + Nav2 stack, but replace the scene with a Gazebo version of the Isaac Lab `EnvTest` layouts located under:

- `source/MyProject/MyProject/tasks/manager_based/EnvTest/config/assets.py`
- `source/MyProject/MyProject/tasks/manager_based/EnvTest/config/layout.py`

The desired interface is a single launch parameter:

- `scene:=Scene0`
- `scene:=Scene1`
- `scene:=Scene2`
- `scene:=Scene3`
- `scene:=Scene4`

Default behavior must use `Scene0`.

## Goal

Port the five fixed `EnvTest` layouts into `wpr_simulation2` as Gazebo worlds, while preserving:

- the current robot model and topic graph
- the current SLAM workflow
- the current Nav2 workflow
- the ability to build and navigate each scene independently

## Non-Goals

- Replacing Gazebo with Isaac Lab
- Reusing Isaac Lab runtime code directly inside ROS launch files
- Auto-generating Gazebo worlds from Isaac Lab Python at runtime
- Making one saved map work across multiple scenes

## Source Geometry To Preserve

From `EnvTest/config/assets.py`:

- corridor clear width: `3.0`
- wall thickness: `0.2`
- wall height: `1.0`
- wall length: `12.0`
- wall center x: `3.0`
- left/right wall center y: `+/- 1.6`
- low obstacle size: `(2.0, 1.5, 0.3)`
- high obstacle size: `(2.0, 1.5, 0.5)`
- support box size: `(0.6, 0.8, 0.2)`
- obstacle center x: `3.0`
- left lane y: `0.75`
- right lane y: `-0.75`
- box center: `(1.0, 0.0)`

From `EnvTest/config/layout.py`:

- `Scene0`: no obstacles
- `Scene1`: left low obstacle
- `Scene2`: left low + right low
- `Scene3`: left low + right high
- `Scene4`: left high + right high + support box

## Design

### 1. World Files

Add five Gazebo worlds under `worlds/`:

- `Scene0.world`
- `Scene1.world`
- `Scene2.world`
- `Scene3.world`
- `Scene4.world`

Each world will:

- use the same Gazebo systems already required by Harmonic
- keep a flat ground plane
- recreate the `EnvTest` corridor using static box geometry
- include only the obstacles active for that scene
- place the support box only in `Scene4`

World content will be authored explicitly as SDF, not generated on the fly.

### 2. Shared World Launcher

Refactor `launch/robocup_home.launch.py` into a scene-selecting launcher. The filename can stay unchanged for compatibility, but its behavior changes:

- add a `scene` launch argument
- default `scene` to `Scene0`
- resolve the world path as `worlds/<scene>.world`
- keep `pose_x`, `pose_y`, and `pose_theta` arguments for robot spawn

This keeps downstream launch files stable while allowing scene switching.

### 3. SLAM Launch

Update `slam.launch.py` to:

- expose a `scene` launch argument
- default it to `Scene0`
- pass `scene` through to the world launcher

This enables:

```bash
ros2 launch wpr_simulation2 slam.launch.py
ros2 launch wpr_simulation2 slam.launch.py scene:=Scene3
```

### 4. Navigation Launch

Update `navigation.launch.py` to:

- expose a `scene` launch argument
- default it to `Scene0`
- pass `scene` through to the world launcher
- resolve the map file as `maps/<scene>.yaml`

This enables:

```bash
ros2 launch wpr_simulation2 navigation.launch.py
ros2 launch wpr_simulation2 navigation.launch.py scene:=Scene3
```

### 5. Map Naming Convention

Navigation maps become scene-specific:

- `maps/Scene0.yaml` / `maps/Scene0.pgm`
- `maps/Scene1.yaml` / `maps/Scene1.pgm`
- `maps/Scene2.yaml` / `maps/Scene2.pgm`
- `maps/Scene3.yaml` / `maps/Scene3.pgm`
- `maps/Scene4.yaml` / `maps/Scene4.pgm`

`navigation.launch.py` must fail clearly if the selected map does not exist yet. The expected user flow is:

1. run `slam.launch.py scene:=SceneN`
2. save `maps/SceneN`
3. rebuild the package so installed maps are updated
4. run `navigation.launch.py scene:=SceneN`

### 6. Robot Spawn Policy

All scenes will share one default spawn pose unless geometry proves a scene-specific spawn is required. The initial implementation should keep one default spawn in the corridor near the start area to minimize branching in launch files.

If a scene later needs a different start pose, that should be introduced as an explicit launch-time mapping keyed by `scene`, not by duplicating launch files.

### 7. README Updates

Update `README.md` to document:

- the new `scene:=SceneN` interface
- per-scene SLAM and navigation flow
- per-scene map save naming
- the requirement to rebuild after saving a map

## File Changes

Expected code changes are limited to:

- `worlds/Scene0.world`
- `worlds/Scene1.world`
- `worlds/Scene2.world`
- `worlds/Scene3.world`
- `worlds/Scene4.world`
- `launch/robocup_home.launch.py`
- `launch/slam.launch.py`
- `launch/navigation.launch.py`
- `README.md`
- tests covering scene selection and map path resolution

## Verification Strategy

### Static Verification

- launch/config tests assert that `scene` is exposed in SLAM and navigation launch files
- launch/config tests assert default scene is `Scene0`
- launch/config tests assert navigation resolves `maps/<scene>.yaml`

### Runtime Verification

For at least `Scene0` and `Scene4`:

1. launch Gazebo and confirm the expected obstacles exist
2. confirm the robot spawns inside the corridor
3. confirm `/scan`, `/odom`, `/cmd_vel`, and `/clock` still work
4. save a scene-specific map
5. launch navigation against that map
6. confirm Nav2 reaches an in-scene goal

## Trade-Offs

### Why explicit `.world` files instead of generation?

Explicit worlds are easier to inspect, debug, and version with the rest of the ROS package. They also avoid introducing a new generator dependency into launch-time execution.

### Why one unified launch instead of separate `scene0_*` launch files?

The user explicitly wants a unified interface. A single `scene` parameter keeps behavior predictable and avoids duplication across SLAM and navigation launch files.

## Risks

- Scene geometry may match Isaac Lab dimensions but still need minor spawn tuning in Gazebo.
- Each scene requires its own navigation map; attempting navigation before map creation will fail.
- If any scene uses a movable support box, navigation maps must be built with that scene configuration fixed and stable.

## Acceptance Criteria

- `slam.launch.py` supports `scene:=Scene0..Scene4`, defaulting to `Scene0`
- `navigation.launch.py` supports `scene:=Scene0..Scene4`, defaulting to `Scene0`
- Gazebo loads the matching `worlds/<scene>.world`
- Nav2 loads the matching `maps/<scene>.yaml`
- `Scene0` and `Scene4` are verified end-to-end
- README documents the full per-scene workflow
