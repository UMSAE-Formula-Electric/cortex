# cortex_rslidar

**Diagram box:** lidar_ws, "rslidar_sdk".

Our own driver for the RoboSense RS-LiDAR-M1 and M1 Plus. It reads the sensor's UDP packets and
decodes them itself, following the packet format in the RoboSense user manual. It does not use
or contain RoboSense's SDK.

| Node | Reads | Publishes |
|---|---|---|
| `rslidar_driver` | MSOP packets on UDP port `msop_port` | `/rslidar_points` (`sensor_msgs/PointCloud2`, 10 Hz) |

Point cloud layout: unorganized, dense, 16 bytes per point, `float32` fields `x`, `y`, `z`,
`intensity`. Axes are the sensor's: x out of the window, y left, z up.

## How it is built

| File | Role |
|---|---|
| `m1_protocol.hpp` | The packet layout: sizes, offsets, scale factors. Read this first. |
| `m1_cloud_assembler.*` | Decodes packets straight into the `PointCloud2` buffer and detects the end of a scan. No ROS node, no socket: fully unit tested with synthetic packets. |
| `udp_receiver.*` | The UDP socket. |
| `internal/rslidar_driver_node.hpp` | The node: one thread that connects the three above. |

## Parameters (read at startup)

| Name | Default | Meaning |
|---|---|---|
| `msop_port` | `6699` | UDP port the sensor sends point data to. |
| `frame_id` | `rslidar` | Frame written into the point cloud header. |
| `min_distance_m`, `max_distance_m` | `0.2`, `200.0` | Returns outside this range are dropped. |
| `use_lidar_clock` | `false` | Stamp with the sensor's clock. Only when the sensor is time-synced. |

## Network setup

The sensor sends to a fixed destination IP and port, set in its web interface. RoboSense's
factory defaults are sensor `192.168.1.200`, destination `192.168.1.102`, MSOP port `6699`.
Give the Jetson's Ethernet port the destination address. If the node logs "No LiDAR packets",
check that first, then the firewall.

A scan is about 760 kB arriving in under 100 ms. Raise the kernel's receive buffer limit on the
Jetson so packets are not dropped when the receive thread is briefly descheduled:

```bash
sudo sysctl -w net.core.rmem_max=8388608
```

## Status

- Decoder, scan splitting and the UDP path are unit tested, including a test that sends packets
  over a real socket through the node.
- **Not yet run against a real M1 Plus.** Compare the first clouds against RoboSense's own viewer.

## To do

- [ ] First light with the real sensor.
- [ ] DIFOP packets (port 7788): device status and temperature. Not needed to decode points.
- [ ] Per-point timestamps for motion compensation, if perception needs them.
