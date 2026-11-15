# cortex_mcu_interface

**Diagram box:** MCU Interface. **Section:** Firmware.

The boundary between the autonomy stack and the car. Everything that crosses it is a CAN frame,
bridged to ROS by the standard `ros2_socketcan` package (`/from_can_bus`, `/to_can_bus`).

| Node | Subscribes | Publishes |
|---|---|---|
| `odometry` | `/from_can_bus` | `/odometry/steer`, `/odometry/imu`, `/odometry/wss` |
| `throttle_control` | `/control/throttle` | `/to_can_bus` (motor and brake frame, 100 Hz) |
| `steer_control` | `/control/steer` | `/to_can_bus` (steering frame, 100 Hz) |

## The CAN layout lives in one file

[`can_protocol.hpp`](include/cortex_mcu_interface/can_protocol.hpp) holds every CAN ID, scale
factor and encode or decode function. **All of its values are placeholders.** Replace them with
the team DBC. Nothing else in the stack knows the CAN layout.

## Behaviour when commands stop

Both control nodes send on their own timer, so the MCU sees a steady heartbeat.

- `throttle_control`: a command older than `command_timeout_seconds` is replaced by zero throttle
  and zero brake. Brake wins if a command asks for both. Throttle is capped at `max_throttle`.
- `steer_control`: once the command is older than `command_timeout_seconds` the node stops
  sending. No steering angle is safe in every situation, so the actuator's own watchdog decides.
  Angles are limited to plus or minus `max_steering_angle_rad`.

These are software conveniences, not the safety system. The EBS and the shutdown circuit must not
depend on this code.

## Parameters

| Node | Name | Default | Meaning |
|---|---|---|---|
| `odometry` | `steering_angle_offset_rad` | `0.0` | Zero-point correction for the steering sensor. |
| `throttle_control` | `command_rate_hz` | `100.0` | Send rate. Read at startup. |
| `throttle_control` | `command_timeout_seconds` | `0.1` | Age at which a command is discarded. |
| `throttle_control` | `max_throttle` | `0.2` | Throttle cap, 0 to 1. Keep low until tested on stands. |
| `steer_control` | `command_rate_hz` | `100.0` | Send rate. Read at startup. |
| `steer_control` | `command_timeout_seconds` | `0.1` | Age at which a command is discarded. |
| `steer_control` | `max_steering_angle_rad` | `0.4` | Steering limit. |

## To do

- [ ] Replace the placeholder IDs and scaling in `can_protocol.hpp` with the DBC.
- [ ] Confirm with the MCU firmware what it does when the steering or throttle frames stop.
- [ ] Add the state machine signals (mission, AS state, EBS status) once they are defined.
