# ROVER SIM

This package contains the rover-specific configuration required to run the Gazebo simulation.

Gazebo itself, the worlds and the maps (including the Git LFS setup) live in [`indomitus_sim`](../../indomitus/indomitus_sim/README.md).

## `sim_gz.launch.py`

Simulation only - stands in for the rover hardware:
- Gazebo world (via `indomitus_sim world.launch.py`), rover spawn, `ros_gz_bridge`, `robot_state_publisher`
- `controller_manager` runs inside Gazebo (`gz_ros2_control`); only `diff_bar_effort_controller` (stand-in for the passive diff bar) is spawned here
- software stack (controllers, EKF, `twist_mux`, `drive_manager`) runs separately: `rover_bringup rover.launch.py use_sim:=true`
- restart the software stack freely - Gazebo keeps running, spawners unload controllers on Ctrl+C

| Argument | Default | Description |
|---|---|---|
| `world_name` | `mars_yard` | World to load: `mars_yard`, `nav2_test_world`. |
| `map_year` | `2026` | `mars_yard` map year: `2025`, `2026`. |
| `map_resolution` | `high` | `mars_yard` (2025) mesh resolution: `low`, `medium`, `high`. Ignored for 2026/other worlds. |
| `model_name` | `indomitus_rover` | Name the robot model is spawned under. |
| `spawn_delay` | `5.0` | Seconds to wait before spawning the robot. |
| `extra_xacro_args` | *(empty)* | Extra flags passed to the URDF xacro compiler. |
| `spawn_x` / `spawn_y` / `spawn_z` | `0.0` / `0.0` / `0.5` | Initial spawn coordinates (m). |

**Example:**

```bash
# terminal 1
ros2 launch rover_sim sim_gz.launch.py
# terminal 2
ros2 launch rover_bringup rover.launch.py use_sim:=true
```

Legacy/fallback (2025 map):

```bash
ros2 launch rover_sim sim_gz.launch.py map_year:=2025 map_resolution:=high
```

## `sim_gz_nav2.launch.py`

Includes `sim_gz.launch.py` (with LiDAR/depth simulation xacro args enabled), then after a 10s delay starts `scan_filter`, SLAM, and Nav2.
- needs `rover_bringup rover.launch.py use_sim:=true` alongside to drive

All world/map/model/spawn arguments below are forwarded as-is to `sim_gz.launch.py` — leave them empty to use its defaults.

| Argument | Default | Description |
|---|---|---|
| `world_name` | *(empty → sim_gz default)* | World to load. |
| `map_year` | *(empty → sim_gz default)* | `mars_yard` map year. |
| `map_resolution` | *(empty → sim_gz default)* | `mars_yard` (2025) mesh resolution. |
| `model_name` | *(empty → sim_gz default)* | Robot model name. |
| `spawn_x` / `spawn_y` / `spawn_z` | *(empty → sim_gz default)* | Initial spawn coordinates. |
| `scan_filter_params_file` | *(empty → package default)* | Scan filter params override. |
| `nav2_params_file` | *(empty → package default)* | Nav2 params override. |
| `slam_params_file` | *(empty → package default)* | SLAM params override. |

**Example:**

```bash
ros2 launch rover_sim sim_gz_nav2.launch.py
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
