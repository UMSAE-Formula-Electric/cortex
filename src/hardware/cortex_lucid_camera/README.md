# cortex_lucid_camera

**Diagram box:** camera_ws, "LUCID Driver / arena_sdk".

Our own driver for LUCID cameras, written against LUCID's ArenaSDK C++ API.

| Node | Reads | Publishes |
|---|---|---|
| `lucid_camera_driver` | frames from the camera (ArenaSDK) | `/color/image_raw` (`sensor_msgs/Image`) |

A capture thread waits for each frame, copies it once into an image message and publishes it.
If no camera is found, or it drops out, the node retries once a second.

## Parameters (read at startup)

| Name | Default | Meaning |
|---|---|---|
| `serial` | `""` | Camera to open. Empty opens the first one found. Quote it in YAML. |
| `frame_id` | `camera` | Frame written into the image header. |
| `pixel_format` | `rgb8` | `rgb8`, `bgr8`, `mono8` or a `bayer_*8` encoding. |
| `width`, `height` | `0` | Image size [px]. 0 keeps the full sensor. |
| `exposure_time_us` | `-1.0` | Fixed exposure [us]. Negative keeps automatic exposure. |
| `gain_db` | `-1.0` | Fixed gain [dB]. Negative keeps automatic gain. |
| `frame_rate_hz` | `0.0` | Frame rate limit [Hz]. 0 means no limit. |

## The ArenaSDK

The SDK is a vendor download from LUCID (Linux x64 and ARM64), not an apt package. CMake looks
for it in `ARENA_SDK_ROOT`, then where the SDK installer registers it
(`/etc/ld.so.conf.d/Arena_SDK.conf`), then `/opt/ArenaSDK*`.

- **SDK found:** `src/camera_driver/arena_device.cpp` is compiled and the node drives a camera.
- **SDK not found:** `arena_device_unavailable.cpp` is compiled instead. The workspace still
  builds, and the node logs "built without the ArenaSDK" when it tries to open a camera. This is
  the normal state on laptops and in CI.

## Status

- The node logic (threading, retry, stamping) is unit tested with a fake camera.
- `arena_device.cpp` and `cmake/FindArenaSDK.cmake` have **not** been compiled against the real
  SDK or run with a camera yet. Expect to fix small things on the first build on the Jetson.

## To do

- [ ] Build on the Jetson with the ArenaSDK installed and stream from a real camera.
- [ ] Stamp images with the camera's clock once the cameras are time-synced (PTP).
- [ ] More than one camera: the SDK allows one `OpenSystem()` per process, so a second camera
      needs the system handle shared between node instances, plus a topic name per camera.
