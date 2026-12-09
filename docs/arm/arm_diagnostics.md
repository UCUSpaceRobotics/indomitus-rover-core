# Arm diagnostics — joint load logging

`arm_diagnostics` records how hard each arm joint works, so motors for the next arm can be chosen from real numbers.

## Where the numbers come from

Every motor (Steadywin on joints 1-3, Damiao on the wrist joints) reports its own **measured torque in N·m** in the CAN feedback frame. `arm_hardware_interface` stores it and exposes it as the standard `effort` state interface (sign aligned with the URDF joint, like velocity), so `joint_state_broadcaster` publishes it in `/arm/joint_states`. Nothing is converted from motor current: the feedback has no current field.

Notes on the data:

- The torque is quantised: 12 bits over ±48 N·m (Steadywin, step ≈ 0.023 N·m) and ±18 N·m (Damiao, step ≈ 0.009 N·m). A value stuck at the end of that range is the sensor scale saturating, not a real maximum.
- With `use_fake_hardware:=true` the effort is always 0; only real hardware gives real load.
- The gripper fingers have no load sensor and are not logged.

## How to use logging

```bash
# on the arm (real hardware), logging on
ros2 launch arm_bringup arm.launch.py use_fake_hardware:=false log:=true

# choose where the files go
ros2 launch arm_bringup arm.launch.py use_fake_hardware:=false log:=true log_dir:=~/arm_logs

# or run only the logger next to an already running arm
ros2 launch arm_diagnostics joint_load_logger.launch.py log_dir:=~/arm_logs
```

| Launch argument | Default | Meaning |
|---|---|---|
| `log` | `false` | Turn the logger on (`arm.launch.py` only) |
| `log_dir` | `logs/` (`/work/logs` in the dev container) | Folder for the CSV files, created if missing |

Each run writes a new file `arm_log_YYYY-MM-DD_HH-MM-SS.csv`; an existing file is never overwritten.

## File format

One row per joint per `/arm/joint_states` message:

| Column | Unit |
|---|---|
| `time_s` | seconds (ROS time of the message) |
| `joint` | joint name |
| `position_rad` | rad |
| `velocity_rad_s` | rad/s |
| `effort_Nm` | N·m, measured by the motor |

## Design notes

- Rows are queued by the subscription callback and written by a separate thread (`load_log.py`), so a slow disk never delays the ROS executor. The control loop runs in `controller_manager` and is not touched either way.
- A write error (full disk, unplugged drive) is reported once in the console and the logger stops writing; the arm keeps running.
- Layout follows `rover_diagnostics` (separate node + log class + launch file + tests).

## Tests

```bash
colcon test --packages-select arm_diagnostics && colcon test-result --verbose
```
