# rover_hardware_interface

ROS2 `hardware_interface::SystemInterface` for all rover chassis motors:
- **Steadywin** — steer motors (V3.06b0 custom CAN protocol)
- **Damiao** — drive motors (MIT-style CAN protocol)

Communicates directly with `can0` via SocketCAN.

## Architecture

```
ros2_control
    ↓
RoverHardware (SystemInterface)
    ↙               ↘
Steadywin         Damiao
steer motors      drive motors
    ↘               ↙
        can0
```

## State & Command Interfaces

| Joint | Command | State |
|---|---|---|
| `*_wheel_mount_joint` (steer) | `position` | `position` |
| `*_wheel_joint` (drive) | `velocity` | `velocity`, `position` |

Joint names follow URDF (order matters, it maps to the motor IDs below): `fl_wheel_mount_joint`, `fr_wheel_mount_joint`, `bl_wheel_mount_joint`, `br_wheel_mount_joint`, `fl_wheel_joint`, `fr_wheel_joint`, `bl_wheel_joint`, `br_wheel_joint`.

## Motor IDs (`rover_description/urdf/rover.ros2_control.xacro`)

| Role | Type | IDs [FL, FR, RL, RR] |
|---|---|---|
| Steer | Steadywin | 11, 13, 17, 15 |
| Drive | Damiao | 10, 12, 16, 14 |

## CAN Protocol Notes

- **Steadywin steer** — absolute position via `0xC2` (counts = `angle_rad × 16384 / 2π`). Init: clear fault (`0xAF`) → position=0 (`0xC2`)
- **Damiao drive** — velocity via `0x200+id` with IEEE 754 float (rad/s). Init: set velocity mode (`0x7FF`, extended frame) → enable (`0xFC`)
- `0x7FF` must be sent as extended frame due to a ros2_socketcan bug on Humble

## Lifecycle

Motors are **disabled by default** on activation. Enable/disable is controlled by drive_manager_node.

## Clearing drive-motor faults

```
ros2 service call /rover_hardware_node/clear_motor_errors std_srvs/srv/Trigger
```

Sends the Damiao clear-error frame (`FF FF FF FF FF FF FF FB`) to every drive
ID — equivalent to `cansend can0 00A#FFFFFFFFFFFFFFFB` and friends. Bound to
joystick button (`clear_errors_button`). The motors are left **disabled**
afterwards, per the Damiao protocol; re-enable by cycling the motor button.

Works whether or not the hardware component is active: while it is inactive the
shared CAN socket is closed, so the service opens a short-lived TX-only socket
just for these four frames.

## Known Issues

- Damiao voltage/current not available via CAN (UART debug interface only)
- No CAN bus loss watchdog — if `can0` drops mid-operation, motors hold last command until hardware timeout
