# ROVER SIM

This package contains the rover-specific configuration required to run the Gazebo simulation.

Gazebo itself, the worlds and the maps (including the Git LFS setup) live in [`indomitus_sim`](../../indomitus/indomitus_sim/README.md).

## `spawn.launch.py`

Spawns the rover into an **already-running** Gazebo - stands in for the rover hardware only:
- rover model, `ros_gz_bridge`, `robot_state_publisher`
- `controller_manager` runs inside Gazebo (`gz_ros2_control`); only `diff_bar_effort_controller` (stand-in for the passive diff bar) is spawned here
- software stack (controllers, EKF, `twist_mux`, `drive_manager`) runs separately: `rover_bringup rover.launch.py use_sim:=true`
- restart the software stack freely - Gazebo keeps running, spawners unload controllers on Ctrl+C
- no world and no fixed delay: start it before or after Gazebo, it waits

Usually started for you by [`indomitus_sim sim.launch.py`](../../indomitus/indomitus_sim/README.md).

| Argument | Default | Description |
|---|---|---|
| `sensors` | `false` | Simulate the LiDAR scan and ZED2i depth (needed for navigation). |
| `model_name` | `indomitus_rover` | Name the robot model is spawned under. |
| `spawn_x` / `spawn_y` / `spawn_z` | `0.0` / `0.0` / `0.5` | Initial spawn coordinates (m). |
| `rover_namespace` | `$ROVER_NAMESPACE` or `rover` | ROS namespace of the rover nodes/topics. |

Mesh `package://` URIs are rewritten to absolute `file://` paths in the copy of the URDF handed to Gazebo, so the spawn doesn't depend on `GZ_SIM_RESOURCE_PATH` being set before Gazebo started.

**Example** (into a world started separately):

```bash
ros2 launch indomitus_sim sim.launch.py world:=nav2_test_world rover:=false
ros2 launch rover_sim spawn.launch.py sensors:=true
ros2 launch rover_bringup rover.launch.py use_sim:=true
```

## `sim_gz_full.launch.py`

Launches a combined rover + arm robot in Gazebo (single `robot_description`, arm-aware bridge/controllers), and optionally spawns the switch panel task board.
- still all-in-one: spawns its own controllers, EKF, `twist_mux`, `drive_manager` - don't run `rover.launch.py use_sim:=true` alongside

| Argument | Default | Description |
|---|---|---|
| `world_name` | `world_demo` | World to load. |
| `model_name` | `indomitus_rover` | Name the robot model is spawned under. |
| `arm_camera` | `true` | Enable the arm wrist camera render/bridge. |
| `spawn_panel` | `true` | Also spawn the switch panel task board. |
| `panel_x` / `panel_y` / `panel_z` / `panel_yaw` | `2.0` / `0.0` / `0.5` / `3.14159` | Panel spawn pose. |

**Example:**

```bash
ros2 launch rover_sim sim_gz_full.launch.py spawn_panel:=false
```
