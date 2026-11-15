# Filling in a node, and adding a new one

Every node in the stack is built the same way. Once you have read one, you can read them all.
The examples below use `sensor_fusion` in `src/perception/cortex_perception`.

## The files of a node

```
cortex_perception/
  CMakeLists.txt
  package.xml
  config/params.yaml                                     values used on the car
  include/cortex_perception/sensor_fusion/
    sensor_fusion_node.hpp                               1. public wrapper (do not edit)
    parameters.hpp                                       2. the node's parameters
    internal/sensor_fusion_node.hpp                      3. THE NODE: this is where you work
  src/sensor_fusion/
    sensor_fusion_node.cpp                               1. wrapper source (do not edit)
    parameters.cpp                                       2. parameter names, defaults, limits
    main.cpp                                             standalone executable (do not edit)
  test/test_sensor_fusion_node.cpp                       4. unit tests
```

1. **The wrapper** is what `cortex_pipeline` constructs. It only owns the implementation. You
   never need to change it.
2. **`Parameters`** is a small class with one public field per parameter.
3. **The implementation** in `internal/` is a class template. Its template parameter is the
   *container*, the object that creates publishers, subscriptions and timers. On the car the
   container creates real ROS entities. In a unit test it creates fakes, so a test can hand the
   node a message and look at what it published, with no ROS graph running.
4. **The tests** construct the implementation with the test container.

## Filling in an existing node

Open `internal/<node>_node.hpp`. The constructor already wires every topic on the diagram. Find
the function marked `TODO(<your section>)`: it has the inputs as arguments and returns the
output. Replace its body.

```cpp
std::vector<cortex_interfaces::msg::Cone> detect_cones(
  const sensor_msgs::msg::PointCloud2 & point_cloud, const sensor_msgs::msg::Image * image) const
{
  // your algorithm
}
```

Rules that keep the pipeline fast and predictable:

- **Do not block.** A callback that takes longer than the period of its input makes the node fall
  behind. Measure before you merge.
- **No locks, no extra threads.** Each node runs on a single thread, so two of its callbacks never
  run at the same time. Member variables are safe to use from any callback.
- **Publish with `std::make_unique`.** Build the message in a `std::unique_ptr` and
  `publish(std::move(message))`. Subscribers in the same process then receive a pointer to it
  instead of a copy.
- **Subscription callbacks take a shared pointer to a const message.** Take it by value and
  `std::move` it into a member when the node keeps the message for later. Take it by const
  reference when the callback only reads it.
- **Use the constants.** Topic names come from `cortex_utils/topics.hpp`, frame names from
  `cortex_utils/frames.hpp`, QoS from `cortex_utils/qos.hpp`. Never type a topic name as a string.
- **Put heavy algorithms in their own files.** Keep the node header about wiring. A cone
  detector belongs in `sensor_fusion/cone_detector.hpp` and `.cpp`, with its own tests, called
  from the node.

## Adding a parameter

Three edits, all in the node's own files.

`parameters.hpp`: add a field.

```cpp
double cluster_tolerance_m{};
```

`parameters.cpp`: add a name, declare it with a description and limits, and read it.

```cpp
constexpr char kClusterToleranceName[] = "cluster_tolerance_m";

// in declare_parameters()
cortex_utils::declare_parameter(
  node_, kClusterToleranceName, 0.3,
  "Points closer together than this belong to the same cone [m].",
  cortex_utils::ParameterRange{0.01, 2.0});

// in update_parameters()
node_.get_parameter(kClusterToleranceName, cluster_tolerance_m);
```

`config/params.yaml`: set the value used on the car.

Use it in the node as `parameters_.cluster_tolerance_m`. It can now be changed while the car is
running (`ros2 param set /sensor_fusion cluster_tolerance_m 0.4` or the Foxglove parameter
panel), and ROS rejects values outside the limits. Put the unit in the name (`_m`, `_seconds`,
`_rad`, `_hz`) and write the description for the person tuning the car at the track.

## Adding a topic

1. Add the name to `cortex_utils/topics.hpp` and a row to the table in
   [architecture.md](architecture.md). If the message type is new, add a `.msg` file to
   `cortex_interfaces` and list it in that package's `CMakeLists.txt`. Use a standard ROS message
   when one fits.
2. In the publishing node, add a member and create it in the constructor:

   ```cpp
   // member
   cortex_utils::PublisherOf<ContainerT, cortex_interfaces::msg::ConeArray> debug_publisher_;

   // constructor initializer list, in the same order as the members are declared
   debug_publisher_{container.template create_publisher<cortex_interfaces::msg::ConeArray>(
     *node_, cortex_utils::topics::kPerceptionDebug, cortex_utils::qos::latest())},
   ```

3. In the subscribing node, the same with `SubscriptionOf` and `create_subscription`, passing a
   lambda as the callback.

Declare publishers before subscriptions in the class. Members are created in declaration order,
so a callback can then never run before the publisher it uses exists.

## Writing a test

```cpp
class SensorFusionNodeTest : public cortex_utils::testing::RosTest
{
protected:
  TestContainer container_;
  internal::SensorFusionNode<TestContainer> node_{container_, rclcpp::NodeOptions()};
};

TEST_F(SensorFusionNodeTest, PublishesOneConeArrayPerPointCloud)
{
  sensor_msgs::msg::PointCloud2 point_cloud;
  container_.subscription<sensor_msgs::msg::PointCloud2>(cortex_utils::topics::kLidarPoints)
    ->deliver(point_cloud);

  auto cones_publisher = container_.publisher<ConeArray>(cortex_utils::topics::kPerceptionCones);
  ASSERT_EQ(cones_publisher->message_count(), 1u);
}
```

- `deliver(message)` runs the node's subscription callback, as if the message had arrived.
- `publisher<T>(topic)` returns everything the node published on a topic.
- `timer(0)->fire()` runs the node's first timer once. Timers never fire on their own in a test.
- Set parameters for a test with `rclcpp::NodeOptions().parameter_overrides({{"name", value}})`.

Run the tests of one package:

```bash
src/cortex/scripts/build.sh --packages-select cortex_perception
src/cortex/scripts/test.sh --packages-select cortex_perception
```

## Adding a new node

1. Copy the folder of the node most like yours, three times: `include/<package>/<node>/`,
   `src/<node>/` and its test file. Rename the folder, the files, the namespace, the class and the
   header guards.
2. Set the node name in the implementation's constructor: `rclcpp::Node>("<node>", options)`.
3. Register it in the package's `CMakeLists.txt`:

   ```cmake
   cortex_add_node(<node>
     SOURCES
       src/<node>/<node>_node.cpp
       src/<node>/parameters.cpp
     DEPENDENCIES ${dependencies})
   ```

   and add its test file and library to the `ament_add_gtest` block.
4. Add a section for it to `config/params.yaml`.
5. Add it to the pipeline in
   [`cortex_pipeline.cpp`](../src/operations/vehicle_bringup/src/cortex_pipeline.cpp) (one
   `#include`, one `pipeline.add<...>(options)` line) and to the `target_link_libraries` list in
   `vehicle_bringup/CMakeLists.txt`.
6. Add it to the diagram and to [architecture.md](architecture.md).

A new package is the same plus a `package.xml` and a `CMakeLists.txt` copied from a neighbour, and
an entry in `PACKAGES_WITH_PARAMETERS` in `pipeline.launch.py`.

## Before you open a pull request

```bash
src/cortex/scripts/build.sh          # builds with warnings as errors
src/cortex/scripts/test.sh           # all unit tests
src/cortex/scripts/lint.sh --fix     # clang-format, then clang-tidy with the repository rules
```

Naming follows `.clang-tidy`: `UpperCamelCase` types, `snake_case` functions and variables, a
trailing underscore on private members, `kUpperCamelCase` constants. Write full words:
`cones_publisher_`, not `pub_`.
