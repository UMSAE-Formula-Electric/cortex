# cortex_interfaces

Message types specific to the car. Everything else in the pipeline uses standard ROS messages
(`sensor_msgs`, `nav_msgs`, `can_msgs`, `std_msgs`).

| Message | Carries | Topics |
|---|---|---|
| `Cone` | One cone: position, position covariance, color, color confidence | inside `ConeArray` |
| `ConeArray` | Cones in one frame | `/perception/cones`, `/slam/map/global`, `/slam/map/local` |
| `WheelSpeeds` | Four wheel speeds [rad/s] | `/odometry/wss` |
| `SteeringAngle` | Measured steering angle at the road wheels [rad] | `/odometry/steer` |
| `SteeringCommand` | Steering setpoint [rad] and rate limit [rad/s] | `/control/steer` |
| `ThrottleCommand` | Throttle and brake, each 0 to 1 | `/control/throttle` |

The vocabulary stays close to `eufs_msgs`, the de facto Formula Student set, so that an adapter
to a simulator stays small.

## Changing a message

A message is a contract between two sections. Agree on the change with both, then edit the
`.msg` file, rebuild everything (`scripts/build.sh`), and update the table in
[docs/architecture.md](../../../docs/architecture.md). Put the unit and the sign convention in
a comment next to every field.
