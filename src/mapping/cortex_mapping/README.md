# cortex_mapping

**Diagram box:** slam_ws. **Section:** Mapping.

Works out where the car is and builds the cone map of the track.

| Node | Subscribes | Publishes |
|---|---|---|
| `initial_pose_guess` | `/odometry/steer`, `/odometry/imu`, `/odometry/wss`, `/slam/map/global` | `/slam/pose_guess` (`nav_msgs/Odometry`, `odom` to `base_link`) |
| `slam` | `/perception/cones`, `/path/finished` | `/slam/map/global`, `/slam/map/local` (`ConeArray`), `/slam/state` (`nav_msgs/Odometry`, `map` to `base_link`) |

- `initial_pose_guess` publishes once per wheel speed message. Its twist is already real: forward
  speed from the wheel speeds and `wheel_radius_m`, yaw rate from the IMU. Its pose is not.
- `slam` publishes all three outputs once per cone detection. When `/path/finished` turns true it
  freezes the map and only localizes.

## Where to work

- [`initial_pose_guess`](include/cortex_mapping/initial_pose_guess/internal/initial_pose_guess_node.hpp),
  function `estimate_pose()`: integrate the twist (dead reckoning), then a filter.
  `robot_localization`'s EKF is the usual starting point.
- [`slam`](include/cortex_mapping/slam/internal/slam_node.hpp), function
  `update_map_and_state()`: data association and the map update. `make_local_map()` currently
  passes the observed cones through, filtered by range.

## Parameters

| Node | Name | Default | Meaning |
|---|---|---|---|
| `initial_pose_guess` | `wheel_radius_m` | `0.2` | Loaded tire radius. |
| `slam` | `local_map_range_m` | `15.0` | Radius of the local map around the car. |
| `slam` | `association_distance_m` | `0.5` | Gate for matching an observed cone to a mapped one. |

## To do

- [ ] Dead reckoning in `estimate_pose()`, then an EKF.
- [ ] Cone map with data association in `update_map_and_state()`.
- [ ] Build the local map from mapped cones, not only the cones seen this frame.
- [ ] Publish TF: `odom -> base_link` from the pose guess, `map -> odom` from SLAM.
- [ ] Decide whether SLAM should take the pose guess as its motion prior (not on the diagram yet).
