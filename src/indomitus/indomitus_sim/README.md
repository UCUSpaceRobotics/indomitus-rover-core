# INDOMITUS SIM

Gazebo worlds and environment models shared by all simulations (rover, arm), and the single entry point that starts the simulation. Robots are spawned into a running world by their own `*_sim` packages.

The simulation is only a digital twin of the hardware: the software runs with the same launch files as on the rover.

```bash
ros2 launch indomitus_sim sim.launch.py rover_sensors:=true           # Gazebo + world + rover
ros2 launch rover_bringup rover.launch.py use_sim:=true                # rover software
ros2 launch rover_bringup navigation.launch.py use_sim_time:=true      # navigation (optional)
```

Or as a mission: `rover-mission start drive-sim` / `nav-sim`. Restarting the software doesn't restart Gazebo.

Desktop-only: pulled in by `indomitus_desktop`, never by `indomitus_robot`, and excluded from rover deploys, so Gazebo never reaches the rover image.

`models/` is on `GZ_SIM_RESOURCE_PATH` through the `<gazebo_ros gazebo_model_path=.../>` export in `package.xml` (applied by `ros_gz_sim`'s `gz_sim.launch.py`), so worlds reference models as `model://<name>`.

## Git LFS

> ⚠️ **Important** Do this before working with simulation!

This package includes large mesh assets tracked with [Git LFS](https://git-lfs.github.com/). Install it once per machine before cloning/pulling, otherwise large mesh files will check out as tiny pointer stubs instead of the real content:

**Linux**
```bash
sudo apt update && sudo apt install git-lfs   
git lfs install
```

**Mac OS**
```bash
brew install git-lfs
```

If you already cloned the repo before installing Git LFS, pull the real files with:

```bash
git lfs pull
```

## Worlds & maps

| World | Map years | Resolutions |
|---|---|---|
| `mars_yard` | `2025`, `2026` | `low`, `medium`, `high` (2025 only; ignored for 2026) |
| `nav2_test_world` | - | - |

## `sim.launch.py`

Gazebo + a world + the selected robots - dependencies go one way only: `indomitus_sim` → `rover_sim`. With `rover:=false`, Gazebo and the world only.

| Argument | Default | Description |
|---|---|---|
| `world` | `mars_yard` | Any `worlds/<name>.sdf`: `mars_yard`, `nav2_test_world`. |
| `map_year` | `2026` | `mars_yard` map year: `2025`, `2026`. |
| `map_resolution` | `high` | `mars_yard` (2025) mesh resolution: `low`, `medium`, `high`. Ignored for 2026/other worlds. |
| `rover` | `true` | Spawn the rover (`rover_sim spawn.launch.py`). |
| `rover_sensors` | `false` | Simulate the rover's LiDAR scan and ZED2i depth (needed for navigation). |
| `rover_namespace` | `$ROVER_NAMESPACE` or `rover` | ROS namespace of the rover's nodes and topics. |
| `rover_x` / `rover_y` / `rover_z` / `rover_yaw` | `0.0` / `0.0` / `0.5` / `0.0` | Rover spawn pose (m, rad). |

**Example:**

```bash
ros2 launch indomitus_sim sim.launch.py world:=nav2_test_world rover_sensors:=true
ros2 launch indomitus_sim sim.launch.py world:=mars_yard map_year:=2025 map_resolution:=low
ros2 launch indomitus_sim sim.launch.py rover_x:=2.0 rover_yaw:=1.57
ros2 launch indomitus_sim sim.launch.py rover:=false                  # world only
```

## Adding a robot

Every robot is its own Gazebo model with its own `gz_ros2_control` plugin, controllers and ROS namespace, so each one runs without the others and they can be combined. The rover does this already (`rover_sim spawn.launch.py`, `/rover`). The arm isn't on the shared simulation yet - `arm_sim arm_gazebo.launch.py` still starts its own world - and is left to the arm team.

A robot's `<robot>_sim/launch/spawn.launch.py` (see `rover_sim`'s as the reference):

- **Spawns into a running Gazebo** - never starts Gazebo or loads a world. `ros_gz_sim create` retries until Gazebo is up, so no fixed delay is needed.
- **Stands in for the hardware only**: model, `ros_gz_bridge`, `robot_state_publisher`, the `controller_manager` inside Gazebo. The software runs with the robot's own bringup in sim mode, the same launch file as on the hardware.
- **Contains only its own `<ros2_control>` blocks**, with one `gz_ros2_control` plugin that has its own `<ros><namespace>` (`/arm`) and controllers YAML. The plugin loads every `<ros2_control>` block in the model, so two robots in one URDF end up sharing one `controller_manager` and one hand-merged controllers file.
- **Sets `GZ_IP`/`IGN_IP` to `127.0.0.1`**, as `sim.launch.py` does, or the bridge and spawner can't reach Gazebo.
- **Rewrites `package://` mesh URIs to absolute `file://` paths** in the URDF handed to Gazebo (`_resolve_package_uris` in `rover_sim`). Gazebo reads its resource path once, at startup, so it can't find meshes of packages it wasn't started with.
- **Doesn't depend on `indomitus_sim`** - dependencies go one way only.

Then wire it into `indomitus_sim`: an `<exec_depend>` in `package.xml`, and one scoped include in `sim.launch.py` with arguments prefixed by the robot's name, the same as `rover`: `<robot>`, `<robot>_sensors`, `<robot>_namespace`, `<robot>_x/y/z/yaw`.

Robots that are physically attached (the arm on the rover) stay separate models and are joined in Gazebo by a joint between the two models - e.g. Gazebo's `DetachableJoint` system, with the rover's `main_body_link` as parent and the arm spawned at its mount pose (`0.2 0 0.1`, see `rover_description`'s `rover.urdf.xacro`). Not by `mount_arm`, which builds the arm into the rover's URDF. This is the planned approach, not tested yet.
