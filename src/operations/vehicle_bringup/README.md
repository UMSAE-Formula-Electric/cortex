# vehicle_bringup

Starts the stack.

| File | Role |
|---|---|
| [`src/cortex_pipeline.cpp`](src/cortex_pipeline.cpp) | The executable. Constructs every node and runs them in one process. Its `main()` reads like the diagram. |
| [`include/vehicle_bringup/node_threads.hpp`](include/vehicle_bringup/node_threads.hpp) | Runs each node on its own thread. |
| [`launch/pipeline.launch.py`](launch/pipeline.launch.py) | Starts `cortex_pipeline` with every package's `config/params.yaml`, plus the CAN bridge. |

## Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `camera` | `true` | Run the camera driver. |
| `lidar` | `true` | Run the LiDAR driver. |
| `can_interface` | `can0` | SocketCAN interface to bridge. `none` runs without a CAN bus. |

```bash
# on the car
ros2 launch vehicle_bringup pipeline.launch.py

# bag replay, simulation, or a laptop with no hardware
ros2 launch vehicle_bringup pipeline.launch.py camera:=false lidar:=false can_interface:=none
```

## To do

- [ ] One launch file per mission (acceleration, skidpad, autocross, trackdrive, inspection).
- [ ] Start the recorder and the Foxglove bridge from the launch file.
