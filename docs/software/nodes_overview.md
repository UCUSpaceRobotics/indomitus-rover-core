# Graph

> *not full, needs improvements*

![Graph of nodes](../assets/ros2_graph.png)

# Packages

## 1. `indomitus_interfaces`
Custom ROS2 messages, services, and actions used across all packages.

**Messages:**
- **`ChassisStatus`** — complete status report from all motors
- **`MotorStatus`** — individual motor state (kinematic and electrical data)

**Services:**
- `GetWeight`, `SetSteerZero`, `SetTrafficLight`

**Actions:**
- `ContainerLid`

---

## 1a. `indomitus_can`
Shared CAN bridge (rover + arm), so arm doesn't depend on `rover_bringup`.

- `can.launch.py` — `ros2_socketcan` sender/receiver lifecycle nodes on `/to_can_bus` / `/from_can_bus`; fails if `interface` isn't UP; `receiver_filters` per caller (rover `300:700`, arm its tool IDs)

---

## 2. `rover_hardware_interface` (C++)
ros2_control `SystemInterface` plugin responsible for low-level communication with motors over CAN bus.

Communicates with two motor types:
- **Steer Motors (Steadywin V3.06b0):** 4 motors (IDs: 11, 13, 15, 17)
- **Drive Motors (Damiao J10010):** 4 motors (IDs: 10, 12, 14, 16)

**Protocols:** `damiao_protocol.hpp`, `steadywin_protocol.hpp`

Loaded as a ros2_control hardware plugin (`rover_hardware_interface/RoverHardwareInterface`) via `rover_description/urdf/rover.ros2_control.xacro`, conditionally on `use_sim:=false` — no standalone node or launch file.

**Tests:** `test/test_protocols.cpp`

---

## 3. `rover_controller` (C++)
ros2_control controller plugins implementing swerve-drive kinematics and odometry.

- **`swerve_controller`** (`RoverSwerveController`) — `/cmd_vel` → per-wheel steering angle + drive velocity.
  - Smooths the twist as *shape + magnitude*, so a throttle change leaves steering angles alone.
  - Reads drive velocity state to detect real standstill.
  - Hardware: spawned **inactive**; `drive_manager_node` activates it on drive power (seeds steering
    from live encoders). Simulation: spawned active.
- **`odometry_controller`** — reads wheel feedback and publishes odometry
- **`ackermann_controller`** *(planned)* — Ackermann steering with fixed rear wheels, only front wheels steer
- **`dual_ackermann_controller`** *(planned)* — Ackermann steering with symmetric front and rear wheel steering

Loaded as plugins via `rover_bringup/config/controllers.yaml` (real hardware) or `controllers_sim.yaml` (simulation), spawned by `control.launch.py` — not launched directly.

**Launch files:**
- `control.launch.py` — shared controller-manager/spawner logic, toggled via a `use_sim` argument (sim: no `ros2_control_node`, Gazebo hosts the controller_manager); used by `rover.launch.py`. Spawners run with `--unload-on-kill`, so the stack can restart against a running Gazebo

---

## 4. `rover_bringup`
Main launch and configuration package for the real rover.

**Launch files:**
- `rover.launch.py` — top-level bringup; `use_sim:=true` runs only the software stack (controllers, EKF, `twist_mux`, `drive_manager`) against a running `indomitus_sim/sim.launch.py`, skipping hardware nodes and `robot_state_publisher`. Otherwise real hardware: composes `indomitus_can`'s `can.launch.py`, `rover_description`'s `robot_state_publisher.launch.py`, `rover_controller`'s `control.launch.py`, `rover_drive`'s `twist_mux.launch.py` and `drive_manager.launch.py`, plus includes from `rover_peripherals` and `rover_localization`. No cameras - see `cameras.launch.py`
- `cameras.launch.py` — `rover_cameras`' `cameras.launch.py` (`use_cameras`, `cameras`) + `rover_sensors`' `zed2i.launch.py` via `zed2i_mode` (`rgb`/`nav`/`record`/unset — unset skips the ZED). Separate from `rover.launch.py` so cameras restart without stopping drive

**Config:**
- `controllers.yaml` — ros2_control controller parameters (real hardware)
- `controllers_sim.yaml` — ros2_control controller parameters (sim; also loaded by `gz_ros2_control`)

**Python module:**
- `rover_bringup/launch_utils.py` — shared launch-file helpers used across packages; `include_launch` wraps each include in a scoped `GroupAction`, so its arguments don't leak into the caller

> Note: `gamepad.launch.py` and `container.launch.py` now live in `rover_teleop` and `rover_peripherals` respectively, not here.

---

## 5. `rover_description`
URDF/xacro robot description files and 3D meshes. Sim/real-agnostic — differences are handled via xacro arguments rather than separate files.

**URDF:**
- `rover.xacro` — top-level entry point; declares shared args (`use_sim`, `can_interface`) and includes the pieces below
- `rover.urdf.xacro` — physical robot description (links, joints, meshes, inertials)
- `rover.ros2_control.xacro` — `<ros2_control>` hardware definitions for both sim (`gz_ros2_control/GazeboSimSystem`) and real (`rover_hardware_interface/RoverHardwareInterface`), branched via `xacro:if`/`xacro:unless` on `use_sim`
- `camera.xacro` — camera link/sensor definition

**Launch files:**
- `launch/robot_state_publisher.launch.py` — shared `robot_state_publisher` launch, parameterized by `xacro_file`, `xacro_args`, and `use_sim_time`; used by both `rover_bringup/rover.launch.py` and `rover_sim/spawn.launch.py`

**Meshes:** suspension components (`rocker`, `wheel`, `wheel_mount`, `central_axii`), plus arm, navigation, and science subfolders.

---

## 6. `rover_teleop` (Python)
Teleoperation. How sources coexist: [control_sources.md](control_sources.md).

- **`gamepad_interpreter_node`** — `Joy` → `Twist` (`cmd_vel_joy` or `cmd_vel_remote`); buttons are `Trigger` requests to `drive_manager_node` / lights; paints the light bar from `drive/state`; on stale `/joy` sends a few zeros, then goes quiet.
- **`keyboard_teleop_node`** — laptop keyboard, `ros2 run` only (reads its own terminal); feeds a second interpreter → `cmd_vel_remote`. Keys: `config/keyboard.yaml`.
- `launch/gamepad.launch.py` — `source:=remote` (default, laptop: `/rover/remote/joy`) or `source:=rover` (wired: `/rover/joy`, from `rover.launch.py`).
- `config/gamepad.yaml` — button layout, the only place a function gets a button (`-1` = off; dataset buttons off).

---

## 6a. `rover_drive` (Python)
The drive command path between the operators and the swerve controller. Used by the onboard joystick, the ground station and Nav2 alike; runs in hardware and in simulation.

- **`drive_manager_node`** — owns motors, swerve-controller activation, compact mode, and the post-clear-errors inhibit, and publishes them latched on `drive/state`. Each is offered twice: `SetBool` for the ground station's latching switches, `Trigger` on `.../toggle` for the joystick's momentary buttons. `drive/power` does the hardware-component transition and the controller switch as one operation, so no caller has to sequence them.

  Launched from `rover_bringup/launch/rover.launch.py` and the sim launches, **not** from `gamepad.launch.py`: the ground station has to be able to power the drive with no gamepad plugged into the rover.

| Service | Type |
|---|---|
| `/drive/power` | `std_srvs/SetBool` |
| `/drive/power/toggle` | `std_srvs/Trigger` |
| `/drive/compact` | `std_srvs/SetBool` |
| `/drive/compact/toggle` | `std_srvs/Trigger` |
| `/drive/clear_errors` | `std_srvs/Trigger` |

- **`twist_mux`** — picks which `cmd_vel_*` input reaches `/cmd_vel` (priorities and timeouts in `config/twist_mux.yaml`).
- **`drive_source_lamp_node`** — tower lamp: red = an autonomous source is driving, green = manual, off = nothing.

**Launch files:**
- `launch/drive_manager.launch.py` — the drive manager (included by rover and sim bringup)
- `launch/twist_mux.launch.py`
- `launch/drive_source_lamp.launch.py`

**Config:**
- `config/drive_manager.yaml` — controller name, hardware component, clear-errors service
- `config/twist_mux.yaml` — `cmd_vel_*` priorities and timeouts

---

## 7. `rover_peripherals` (Python)
Nodes for non-drivetrain devices mounted to the rover body.

- **`rover_container_node`** — controls the sample container mechanism (communicates over CAN, config: `container_can.yaml`)
- **`rover_lighting_node`** — controls rover lighting
- **`rover_power_node`** — power (voltage/current) monitoring via CAN bus; decodes per-sensor CAN frames and republishes as `sensor_msgs/msg/BatteryState` (config: `power_node.yaml`)

**Launch files:**
- `launch/container.launch.py`
- `launch/lighting.launch.py`
- `launch/power_monitor_node.launch.py`

---

## 8. `rover_localization`
State estimation.

- **`ekf_node`** (from `robot_localization`) — sensor fusion for odometry, config `config/ekf_filter.yaml`

**Launch files:**
- `launch/ekf.launch.py` — included by `rover_bringup/rover.launch.py` (real and `use_sim:=true`), with `use_sim_time` set accordingly

---

## 9. `indomitus_sim`
Gazebo itself and the shared environment: worlds and environment models used by all simulations. Robots are spawned into a running world by their own `*_sim` packages (below). Desktop only — in `indomitus_desktop`, never in `indomitus_robot`, and excluded from rover deploys.

**Launch files:**
- `launch/sim.launch.py` — the single entry point: Gazebo + a world + the selected robots. `world:=<name>` (any `worlds/<name>.sdf`), plus `map_year`/`map_resolution` for `mars_yard`; `rover:=true` → `rover_sim/spawn.launch.py` (`rover_sensors:=` forwarded as `sensors:=`, `rover_namespace:=` and the pose `rover_x/y/z/yaw:=` forwarded), `rover:=false` for the world only. Applies the host graphics/`GZ_IP` fixes and fails fast if Git LFS meshes weren't pulled

**Worlds:**
- `worlds/mars_yard.sdf` — Mars yard terrain; its `model://mars_yard` is generated at launch from the chosen map year/resolution
- `worlds/nav2_test_world.sdf` — flat walled test area for navigation

**Models:**
- `models/mars_yard_2025` (`low`/`medium`/`high` resolution), `models/mars_yard_2026` — terrain meshes, tracked with Git LFS. `models/` is exported to `GZ_SIM_RESOURCE_PATH` via `package.xml`, so worlds reference them as `model://<name>`

### 9.1 `rover_sim` (C++)
Rover-specific simulation: spawns the rover into a running Gazebo (started by `indomitus_sim`).

**Launch files:**
- `launch/spawn.launch.py` — spawns the rover into an already-running Gazebo (no world, no fixed delay): includes `robot_state_publisher.launch.py` (with `use_sim:=true`), bridges Gazebo↔ROS2 topics, spawns the robot entity at `spawn_x/y/z/yaw`; `sensors:=true` simulates the LiDAR scan and ZED2i depth. Hosts the controller_manager (`gz_ros2_control`) and spawns only `diff_bar_effort_controller` (stand-in for the passive diff bar) — run `rover_bringup rover.launch.py use_sim:=true` alongside

**Config:**
- `config/bridge_gz.yaml` — `ros_gz_bridge` topic mappings (`/clock`, simulated sensors)

**Controllers:**
- **`rocker_diff_controller`** — simulates passive differential bar suspension behaviour

### 9.2 `arm_sim`
Standalone arm simulation (not yet on an `indomitus_sim` world — still uses its own `worlds/empty.sdf`).

**Launch files:**
- `launch/arm_gazebo.launch.py` — arm in Gazebo with its own controllers, MoveIt (`move_group`) and Servo; `camera`, `end_effector` (`jaw`/`other_tool`/`drill_sampling`) and `spawn_panel` (switch panel task board) arguments
- `launch/arm_gazebo_rviz.launch.py` — the same plus MoveIt RViz

**Config:**
- `config/ros2_controllers.yaml` — arm controllers for the Gazebo-hosted controller_manager
- `config/gz_bridge.yaml`, `config/gz_bridge_no_camera.yaml` — `ros_gz_bridge` mappings with/without the wrist camera
- `config/keyboard_servo_sim.yaml` — keyboard Servo teleop params for sim

---

## 10. `rover_viz`
Visualization tooling.

**Launch files:**
- `launch/rviz.launch.py` — RViz visualization
- `launch/power_monitor_viz.launch.py` — PlotJuggler for live power monitoring under `rover_namespace` (default `$ROVER_NAMESPACE`/`rover`), loading `plotjuggler/power_monitor.xml`

**Config:**
- `rviz/robot.rviz`
- `plotjuggler/power_monitor.xml` — PlotJuggler layout (voltage/current plots per sensor)

---

## 11. `arm/` — Robotic Arm Subsystem
> *New subtree — descriptions below are inferred from package/file names only; please confirm and expand.*

- **`arm_bringup`** — real top-level arm bringup (`arm.launch.py`): MoveIt (`move_group`) + `moveit_servo`, controllers, CAN peripherals, and (optionally) the on-rover half of gamepad teleop, all headless — no `rviz2`/`joint_state_publisher_gui` anywhere in this package.
- **`arm_diagnostics`** (Python) — optional joint load logging (`joint_load_logger_node`): measured torque (Nm), angle and speed of every arm joint from `/arm/joint_states` into one CSV file per run; see [arm diagnostics](../arm/arm_diagnostics.md)
- **`arm_description`** — arm URDF/xacro (`arm_macro.xacro`, `arm_standalone.urdf.xacro`) and meshes (base, forearm, mount, shoulder, wrist_1, wrist_2, jaw_gripper)
- **`arm_hardware_interface`** — ros2_control hardware plugin for the real arm (`plugins.xml`)
- **`arm_moveit_config`** — MoveIt2 configuration only: SRDF, kinematics, joint limits, controllers, Servo config; Setup-Assistant-generated launch files (`move_group`, controller spawning, virtual joint TFs, setup assistant, warehouse DB). No `rviz2` dependency and no hand-written bringup/CAN logic — that lives in `arm_bringup` now, kept separate so this package stays safe to regenerate.
- **`arm_peripherals`** (Python) — `end_effector_can_node`: bridges the end-effector tool's CAN traffic (`can_msgs/Frame` over `ros2_socketcan`) to `end_effector_controller/{command,state}`, same pattern as `rover_peripherals`'s lighting node.
- **`arm_sim`** — standalone arm simulation; see [section 9.2](#92-arm_sim)
- **`arm_tasks`** (Python) — `teach_poses`, `panel_align_node`, `collision_link_reporter`: pure ROS clients against the `/arm` stack, no direct hardware access. Not in `indomitus_robot`, so not in the Jetson production image — run from a dev/ground-station container instead.
- **`arm_teleop`** (Python) — `keyboard_servo_node`/`gamepad_servo_node`: direct keyboard/gamepad control, mirrors rover_teleop's split from task nodes.
- **`arm_viz`** — RViz configs + launch files: bare `rviz.launch.py`, `urdf_preview.launch.py` (pure URDF/TF preview, no ros2_control/CAN), and `moveit_rviz.launch.py` (Motion Planning panel against an already-running `/arm` stack). Not in `indomitus_robot` (desktop only).

---
