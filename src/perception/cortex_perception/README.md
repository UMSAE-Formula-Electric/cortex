# cortex_perception

**Diagram box:** perception_ws. **Section:** Perception.

Turns raw sensor data into cones.

| Node | Subscribes | Publishes |
|---|---|---|
| `sensor_fusion` | `/color/image_raw`, `/rslidar_points` | `/perception/cones` (`ConeArray`, `base_link`) |

The LiDAR sets the pace: one `ConeArray` per point cloud (10 Hz). The newest camera image is
passed to the detector when it was taken within `max_image_age_seconds` of the cloud, otherwise
the detector gets the cloud alone.

## Where to work

[`internal/sensor_fusion_node.hpp`](include/cortex_perception/sensor_fusion/internal/sensor_fusion_node.hpp),
function `detect_cones()`. It receives the point cloud and the image and returns the cones. Today
it returns none.

## Parameters

| Name | Default | Meaning |
|---|---|---|
| `max_image_age_seconds` | `0.05` | Largest image to cloud time difference that is still fused. |
| `max_detection_range_m` | `25.0` | Cones farther than this are not reported. |
| `min_color_confidence` | `0.5` | Below this, a cone is reported with unknown color. |

## To do

- [ ] LiDAR only detector: ground removal, clustering, cone-sized cluster filter.
- [ ] Transform detections from the `rslidar` frame into `base_link` (needs the sensor mounting
      transform from `vehicle_urdf`).
- [ ] Camera color classification (YOLO with TensorRT on the Orin) and the camera to LiDAR
      calibration it needs.
- [ ] Fill in `position_covariance` and `color_confidence` so SLAM can weight detections.
