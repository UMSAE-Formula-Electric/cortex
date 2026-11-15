# cortex_planning

**Diagram box:** pnc_ws (planning half). **Section:** Planning.

Turns the map into paths for the controller.

| Node | Subscribes | Publishes |
|---|---|---|
| `global_path` | `/slam/pose_guess` | `/path/global` (`nav_msgs/Path`, `map`), `/path/finished` (`std_msgs/Bool`) |
| `local_path` | `/slam/map/local`, `/slam/state` | `/path/local` (`nav_msgs/Path`, `base_link`) |

- `local_path` is what the car drives on during the first lap: a path through the cones it can
  currently see. It publishes once per local map.
- `global_path` is the path around the whole track, available once the track is closed. It also
  raises `/path/finished`, which tells SLAM to freeze the map.

## Where to work

- [`local_path`](include/cortex_planning/local_path/internal/local_path_node.hpp), function
  `plan_local_path()`. Today it returns an empty path.
- [`global_path`](include/cortex_planning/global_path/internal/global_path_node.hpp), functions
  `plan_global_path()` and `track_is_closed()`. Today: empty path, never closed.

## Parameters

| Node | Name | Default | Meaning |
|---|---|---|---|
| `local_path` | `lookahead_distance_m` | `10.0` | Length of the local path ahead of the car. |
| `local_path` | `path_point_spacing_m` | `0.5` | Distance between path poses. |
| `global_path` | `closure_distance_m` | `2.0` | Distance to the start pose that counts as a closed lap. |
| `global_path` | `min_lap_length_m` | `50.0` | Distance to travel before a lap can close. |

## To do

- [ ] Centerline through blue and yellow cones (Delaunay triangulation) in `plan_local_path()`.
- [ ] Lap closure detection in `track_is_closed()`.
- [ ] Global path: record the first lap, later optimize a racing line. This needs
      `/slam/map/global`, which the diagram does not route to `global_path` yet.
