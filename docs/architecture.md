# Software pipeline: from the diagram to the code

This page maps the **Software Pipeline** diagram
([Standing Up the Driverless Program](https://calebpollreis.com/fsae/driverless-stack-architecture/),
"Software architecture") onto this repository. Keep the diagram open next to it.

Three rules make the mapping mechanical:

1. **Every coloured box on the diagram is one ROS package**, owned by one team section.
2. **Every rectangle inside a box is one node**: a folder inside that package.
3. **Every arrow is one topic**: a constant in
   [`cortex_utils/topics.hpp`](../src/common/cortex_utils/include/cortex_utils/topics.hpp).

```mermaid
flowchart TB
  camera([Camera])
  lidar([LiDAR])
  can_sensors([Steering angle, IMU, wheel speeds])

  subgraph camera_ws["camera_ws: cortex_lucid_camera"]
    lucid_camera_driver
  end
  subgraph lidar_ws["lidar_ws: cortex_rslidar"]
    rslidar_driver
  end
  subgraph mcu["MCU Interface: cortex_mcu_interface"]
    odometry
    throttle_control
    steer_control
  end
  subgraph perception_ws["perception_ws: cortex_perception"]
    sensor_fusion
  end
  subgraph slam_ws["slam_ws: cortex_mapping"]
    initial_pose_guess
    slam
  end
  subgraph pnc_ws["pnc_ws: cortex_planning and cortex_control"]
    global_path
    local_path
    mpc
  end

  camera --> lucid_camera_driver
  lidar --> rslidar_driver
  can_sensors -- "/from_can_bus" --> odometry
  lucid_camera_driver -- "/color/image_raw" --> sensor_fusion
  rslidar_driver -- "/rslidar_points" --> sensor_fusion
  sensor_fusion -- "/perception/cones" --> slam
  odometry -- "/odometry/steer, imu, wss" --> initial_pose_guess
  odometry -- "/odometry/steer, imu, wss" --> mpc
  slam -- "/slam/map/global" --> initial_pose_guess
  initial_pose_guess -- "/slam/pose_guess" --> global_path
  slam -- "/slam/map/local" --> local_path
  slam -- "/slam/state" --> local_path
  global_path -- "/path/finished" --> slam
  global_path -- "/path/global" --> mpc
  local_path -- "/path/local" --> mpc
  mpc -- "/control/steer" --> steer_control
  mpc -- "/control/throttle" --> throttle_control
  throttle_control -- "/to_can_bus" --> motor([Motor, Brakes])
  steer_control -- "/to_can_bus" --> servo([Steering servo])
```

## Boxes: where each node lives

| Diagram box | Diagram rectangle | Package (under `src/`) | Node name | Section |
|---|---|---|---|---|
| camera_ws | LUCID Driver / arena_sdk | `hardware/cortex_lucid_camera` | `lucid_camera_driver` | Perception |
| lidar_ws | rslidar_sdk | `hardware/cortex_rslidar` | `rslidar_driver` | Perception |
| MCU Interface | odometry | `hardware/cortex_mcu_interface` | `odometry` | Firmware |
| MCU Interface | throttle_control | `hardware/cortex_mcu_interface` | `throttle_control` | Firmware |
| MCU Interface | steer_control | `hardware/cortex_mcu_interface` | `steer_control` | Firmware |
| perception_ws | sensor_fusion | `perception/cortex_perception` | `sensor_fusion` | Perception |
| slam_ws | Initial Pose Guess | `mapping/cortex_mapping` | `initial_pose_guess` | Mapping |
| slam_ws | slam | `mapping/cortex_mapping` | `slam` | Mapping |
| pnc_ws | global_path | `planning/cortex_planning` | `global_path` | Planning |
| pnc_ws | local_path | `planning/cortex_planning` | `local_path` | Planning |
| pnc_ws | mpc | `control/cortex_control` | `mpc` | Planning |

Inside a package, the code of a node `<node>` is always in the same four places:

```
<package>/
  include/<package>/<node>/internal/<node>_node.hpp   the node: topics, callbacks, the TODO to fill in
  include/<package>/<node>/parameters.hpp             its parameters
  src/<node>/parameters.cpp                           parameter names, defaults, descriptions, limits
  config/params.yaml                                  parameter values used on the car
  test/test_<node>_node.cpp                           its unit tests
```

Three packages have no box on the diagram:

| Package | What it holds |
|---|---|
| `common/cortex_interfaces` | The message types that are specific to the car (cones, wheel speeds, commands). |
| `common/cortex_utils` | Shared by every node: topic names, frame names, QoS profiles, parameter helpers, the ROS container. |
| `operations/vehicle_bringup` | `cortex_pipeline`, the executable that runs every node, and the launch file. |

## Arrows: every topic

Standard ROS messages are used wherever one exists. Only signals with no standard equivalent
get a message in `cortex_interfaces`.

| Topic | Message type | Published by | Subscribed by | QoS | Frame |
|---|---|---|---|---|---|
| `/color/image_raw` | `sensor_msgs/Image` | lucid_camera_driver | sensor_fusion | sensor_data | `camera` |
| `/rslidar_points` | `sensor_msgs/PointCloud2` | rslidar_driver | sensor_fusion | sensor_data | `rslidar` |
| `/perception/cones` | `cortex_interfaces/ConeArray` | sensor_fusion | slam | latest | `base_link` |
| `/from_can_bus` | `can_msgs/Frame` | ros2_socketcan | odometry | can_bus | |
| `/to_can_bus` | `can_msgs/Frame` | throttle_control, steer_control | ros2_socketcan | can_bus | |
| `/odometry/steer` | `cortex_interfaces/SteeringAngle` | odometry | initial_pose_guess, mpc | stream | `base_link` |
| `/odometry/imu` | `sensor_msgs/Imu` | odometry | initial_pose_guess, mpc | stream | `imu_link` |
| `/odometry/wss` | `cortex_interfaces/WheelSpeeds` | odometry | initial_pose_guess, mpc | stream | `base_link` |
| `/slam/map/global` | `cortex_interfaces/ConeArray` | slam | initial_pose_guess | latest | `map` |
| `/slam/map/local` | `cortex_interfaces/ConeArray` | slam | local_path | latest | `base_link` |
| `/slam/state` | `nav_msgs/Odometry` | slam | local_path | latest | `map` to `base_link` |
| `/slam/pose_guess` | `nav_msgs/Odometry` | initial_pose_guess | global_path | latest | `odom` to `base_link` |
| `/path/global` | `nav_msgs/Path` | global_path | mpc | latest | `map` |
| `/path/local` | `nav_msgs/Path` | local_path | mpc | latest | `base_link` |
| `/path/finished` | `std_msgs/Bool` | global_path | slam | latest | |
| `/control/steer` | `cortex_interfaces/SteeringCommand` | mpc | steer_control | latest | `base_link` |
| `/control/throttle` | `cortex_interfaces/ThrottleCommand` | mpc | throttle_control | latest | `base_link` |

The four QoS profiles are defined in
[`cortex_utils/qos.hpp`](../src/common/cortex_utils/include/cortex_utils/qos.hpp):

| Profile | Used for | Reliability | Depth |
|---|---|---|---|
| `sensor_data` | images, point clouds | best effort | 1 (newest frame only) |
| `stream` | IMU, wheel speeds, steering angle | reliable | 10 |
| `latest` | maps, paths, state, commands | reliable | 1 (newest value only) |
| `can_bus` | raw CAN frames | reliable | 500 (matches ros2_socketcan) |

Units are SI everywhere (metres, radians, seconds). Axes follow REP 103: x forward, y left, z up.
Positive steering angle steers left.

## What sets the pace of each node

Each node has exactly one trigger that makes it publish. Everything else it subscribes to is just
stored as "the newest value" for the next trigger.

| Node | Publishes when | Rate today |
|---|---|---|
| lucid_camera_driver | a frame arrives from the camera | camera frame rate |
| rslidar_driver | a LiDAR scan is complete | 10 Hz |
| odometry | a sensor frame arrives on the CAN bus | bus rate per signal |
| sensor_fusion | a point cloud arrives | 10 Hz |
| slam | a cone detection arrives | 10 Hz |
| local_path | a local map arrives | 10 Hz |
| initial_pose_guess | a wheel speed message arrives | wheel speed rate |
| global_path | a pose guess arrives | wheel speed rate |
| mpc | its own timer (`control_rate_hz`) | 50 Hz |
| throttle_control, steer_control | their own timer (`command_rate_hz`) | 100 Hz each |

## Where the code and the drawing differ

The node graph matches the drawing one to one, with these exceptions. Update the drawing or the
code when one of them is settled.

1. **`/slam/state` runs the other way.** The drawing has the arrow going from local_path into
   slam. In the code slam publishes it (the car's pose and velocity) and local_path reads it.
2. **Two arrows on the drawing have no label.** They are named here:
   - Initial Pose Guess to global_path is `/slam/pose_guess` (`nav_msgs/Odometry`).
   - odometry to mpc carries the same three `/odometry/...` topics that go to Initial Pose Guess.
3. **The arrows that touch hardware go through a CAN bridge.** "Steering Angle, IMU, Wheel
   Speeds into odometry" is `/from_can_bus`. "throttle_control to Motor and Brakes" and
   "steer_control to Steering Servo" are `/to_can_bus`. The bridge is the standard
   `ros2_socketcan` package, started by the launch file. The CAN IDs and scaling live in one file:
   [`can_protocol.hpp`](../src/hardware/cortex_mcu_interface/include/cortex_mcu_interface/can_protocol.hpp).
4. **pnc_ws is two packages**, `cortex_planning` (global_path, local_path) and `cortex_control`
   (mpc), matching the `planning/` and `control/` folders.
5. **The two sensor drivers are our own code**, not the vendor ROS packages named on the drawing.
   `cortex_lucid_camera` talks to the camera through LUCID's ArenaSDK. `cortex_rslidar` decodes
   the RoboSense M1 / M1 Plus packets itself. They publish the same topics the drawing shows.

Three questions the drawing leaves open, for the sections to decide:

- **global_path has no map input.** Its only input is the pose guess. To plan a racing line it
  will need `/slam/map/global` as well. Adding it is one subscription.
- **slam has no odometry input.** SLAM normally uses the pose guess as its motion prior. On the
  drawing the pose guess only goes to global_path.
- **No node publishes TF yet.** Message headers carry the right frame names, but the
  `map -> odom -> base_link` transforms and the sensor mounting transforms (`vehicle_urdf`) are
  still to do.

## Following one LiDAR scan through the car

1. The sensor sends about 630 UDP packets per scan. A thread inside `rslidar_driver` reads each
   one and decodes its 125 points straight into the buffer of a `PointCloud2` message.
2. When the next scan begins, the driver publishes the finished message on `/rslidar_points`.
3. `sensor_fusion` receives a **pointer to that same message**. It finds the cones (today: none,
   the detector is a TODO) and publishes a `ConeArray` on `/perception/cones`.
4. `slam` updates the map and publishes `/slam/state`, `/slam/map/global` and `/slam/map/local`.
5. `local_path` turns the local map into `/path/local`.
6. On its next 20 ms tick, `mpc` reads the newest path and the newest odometry and publishes
   `/control/steer` and `/control/throttle`.
7. `steer_control` and `throttle_control` send the newest command to the CAN bus every 10 ms.
   If the commands stop arriving for 100 ms, throttle_control sends zero and steer_control stops
   sending.

## Why it is one process

`cortex_pipeline` ([source](../src/operations/vehicle_bringup/src/cortex_pipeline.cpp)) links
every node as a library and runs them all in a single process. Its `main()` reads top to bottom
like the diagram.

- **No copies between nodes.** With intra-process communication a published message is handed
  to subscribers as a pointer. A multi-megabyte image or a 1.3 MB point cloud is written once by
  the driver and read in place by perception. Separate processes would serialize and copy it at
  least twice.
- **One thread per node.** A node never runs two of its callbacks at the same time, so node code
  needs no locks, and a slow cone detector cannot delay the controller.
- **A node that throws stops the whole pipeline.** The process exits and the vehicle-side
  watchdogs see the commands stop. A half-working pipeline must not keep driving.

Tools outside the process (Foxglove, `ros2 topic echo`, `ros2 bag record`) still see every topic
through normal ROS networking. Messages are only serialized for those when one is listening.

## Running it

Inside the dev container (see the [README](../README.md)):

```bash
src/cortex/scripts/build.sh
source install/setup.bash

# on the car
ros2 launch vehicle_bringup pipeline.launch.py

# on a laptop: no camera, no LiDAR, no CAN bus
ros2 launch vehicle_bringup pipeline.launch.py camera:=false lidar:=false can_interface:=none
```

Change a parameter while it runs, without restarting:

```bash
ros2 param set /slam local_map_range_m 12.5
ros2 param describe /mpc target_speed_mps
```

Parameters marked "read at startup" (timer rates, all driver settings) need a restart.

## What has been tested, and what has not

Tested in the dev container (ROS 2 Humble, arm64):

- All 10 packages build with `-Wall -Wextra -Wpedantic -Werror`, and are clean under the
  repository's `.clang-format` and `.clang-tidy`.
- 43 unit tests pass (`scripts/test.sh`).
- The composed pipeline was run end to end with synthetic M1 packets on UDP and synthetic CAN
  frames on `/from_can_bus`: all 11 nodes start, every topic in the table above carries data at
  the expected rate, parameters change live, and Ctrl-C shuts everything down cleanly.

Not tested, because it needs hardware:

- **The camera path against a real camera.** Without the ArenaSDK the package builds with a stand-in
  that reports "built without the ArenaSDK". The SDK code
  ([`arena_device.cpp`](../src/hardware/cortex_lucid_camera/src/camera_driver/arena_device.cpp))
  has never been compiled against the real SDK or run with a camera.
- **The LiDAR driver against a real M1 Plus.** The decoder follows the packet format in the
  RoboSense manual and is tested with synthetic packets only.
- **The CAN layout.** Every ID and scale factor in `can_protocol.hpp` is a placeholder.

Every node except the drivers and the MCU interface is a skeleton: it subscribes, publishes and
handles parameters correctly, and its algorithm is a clearly marked `TODO(<section>)` function
that returns an empty result. See [adding_a_node.md](adding_a_node.md) for how to fill one in.
