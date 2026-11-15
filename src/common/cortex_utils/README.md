# cortex_utils

Header-only building blocks used by every node. Nothing here is specific to one section.

| Header | What it gives you |
|---|---|
| `topics.hpp` | Every topic name in the pipeline, one constant per arrow on the diagram. |
| `frames.hpp` | Coordinate frame names (`map`, `odom`, `base_link`, ...). |
| `qos.hpp` | The four QoS profiles: `sensor_data()`, `stream()`, `latest()`, `can_bus()`. |
| `container.hpp` | `Container`: creates publishers, subscriptions and timers for a node. |
| `parameters.hpp` | `declare_parameter()` with description and limits, and `ParameterRefresh` for live updates. |
| `stoppable_sleep.hpp` | A sleep that ends early when a driver thread is asked to stop. |
| `run_node.hpp` | `run_node<NodeT>()`, the body of every node's `main.cpp`. |
| `testing/test_container.hpp` | `TestContainer`: the fake container for unit tests. |
| `testing/ros_test.hpp` | `RosTest`: GoogleTest fixture for tests that construct a node. |

`cmake/cortex_package.cmake` is loaded by `find_package(cortex_utils)` and provides the three
CMake commands every node package uses: `cortex_package_defaults()`, `cortex_add_node()` and
`cortex_finish_package()`.

## Why a container

A node asks the container for its publishers, subscriptions and timers instead of calling ROS
directly. The container type is a template parameter of the node, so:

- on the car it is `Container`, which forwards straight to ROS with no extra cost;
- in a test it is `TestContainer`, which returns fakes the test can drive.

That is what lets a node be tested in milliseconds with no ROS graph. See
[docs/adding_a_node.md](../../../docs/adding_a_node.md).
