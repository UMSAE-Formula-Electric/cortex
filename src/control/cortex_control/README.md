# cortex_control

**Diagram box:** pnc_ws (control half). **Section:** Planning.

Follows the planned path.

| Node | Subscribes | Publishes |
|---|---|---|
| `mpc` | `/path/global`, `/path/local`, `/odometry/steer`, `/odometry/imu`, `/odometry/wss` | `/control/steer` (`SteeringCommand`), `/control/throttle` (`ThrottleCommand`) |

A timer sets the pace: both commands are published every cycle (`control_rate_hz`, 50 Hz) from
the newest path and the newest odometry. Publishing every cycle matters: the MCU interface
treats a command older than 100 ms as lost.

## Where to work

[`internal/mpc_node.hpp`](include/cortex_control/mpc/internal/mpc_node.hpp), function `solve()`.
It fills in the two commands. Today it leaves them at zero: straight ahead, no torque, no brake.

Every `latest_*` input is `nullptr` until its first message arrives. Check before use, and
command zero when an input is missing.

## Parameters

| Name | Default | Meaning |
|---|---|---|
| `control_rate_hz` | `50.0` | Control loop rate. Read at startup. |
| `horizon_steps` | `20` | Prediction horizon length. |
| `target_speed_mps` | `3.0` | Speed to hold along the path. |
| `max_steering_angle_rad` | `0.4` | Largest steering angle to command. |

## To do

- [ ] Pure pursuit on `/path/local` plus a speed PI loop: the first controller to drive the car.
- [ ] Switch to `/path/global` once it is non-empty.
- [ ] The MPC itself, once the vehicle model is identified.
