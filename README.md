# cortex

UMSAE Formula Electric's driverless stack: one C++ / ROS 2 Humble workspace that takes camera
images, LiDAR scans and CAN signals in, and sends steering, throttle and brake commands out.

- **[docs/architecture.md](docs/architecture.md)**: the software pipeline diagram mapped onto
  the code, box by box and arrow by arrow. Start here.
- **[docs/adding_a_node.md](docs/adding_a_node.md)**: how to fill in your section's node, add a
  parameter, add a topic and write a test.

## Quickstart

Everything builds and runs inside one Docker image, so the host only needs Docker.

```bash
# once
docker build -t cortex-dev docker/

# every session, from the repository root
docker run --rm -it -v "$PWD":/workspace/src/cortex -w /workspace cortex-dev
```

Inside the container:

```bash
src/cortex/scripts/build.sh          # build every package
src/cortex/scripts/test.sh           # run the unit tests
colcon test-result --verbose         # see which tests failed, if any
src/cortex/scripts/lint.sh --fix     # clang-format and clang-tidy

source install/setup.bash
ros2 launch vehicle_bringup pipeline.launch.py camera:=false lidar:=false can_interface:=none
```

That last command runs the whole pipeline on a laptop with no hardware attached. In a second
terminal (`docker exec -it <container> bash`, then source the two setup files) look at it with
`ros2 node list` and `ros2 topic list -t`.

To build or test one package, pass colcon's selector through:
`src/cortex/scripts/build.sh --packages-select cortex_perception`.

## Layout

```
cortex/
├── docs/                          architecture.md, adding_a_node.md
├── docker/Dockerfile              the dev and build image
├── scripts/                       build.sh, test.sh, lint.sh, foxglove_bridge.sh
└── src/
    ├── common/
    │   ├── cortex_interfaces/     message types specific to the car
    │   └── cortex_utils/          topic names, QoS, parameters, the ROS container, CMake helpers
    ├── hardware/
    │   ├── cortex_lucid_camera/   camera_ws:      lucid_camera_driver
    │   ├── cortex_rslidar/        lidar_ws:       rslidar_driver
    │   └── cortex_mcu_interface/  MCU Interface:  odometry, throttle_control, steer_control
    ├── perception/
    │   └── cortex_perception/     perception_ws:  sensor_fusion
    ├── mapping/
    │   └── cortex_mapping/        slam_ws:        initial_pose_guess, slam
    ├── planning/
    │   └── cortex_planning/       pnc_ws:         global_path, local_path
    ├── control/
    │   └── cortex_control/        pnc_ws:         mpc
    └── operations/
        └── vehicle_bringup/       cortex_pipeline (runs every node in one process) and launch
```

Each package has a README with its topics, its parameters and its to-do list.

## Status

The pipeline is a working skeleton. Every node on the diagram exists, is wired to the right
topics with the right message types, handles its parameters and has unit tests. The two sensor
drivers and the CAN interface contain real logic. The perception, mapping, planning and control
algorithms are clearly marked `TODO(<section>)` functions that return empty results, ready to
be filled in.

What has and has not been tested, including on real hardware, is listed at the end of
[docs/architecture.md](docs/architecture.md).
