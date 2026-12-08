# delivery_bot_occupancy

Occupancy-grid mapping from the scans and the stereo points.

| | |
| --- | --- |
| Card | [delivery_bot_core#13](https://github.com/leonst2/delivery_bot_core/issues/13) |
| Language | C++ (rclcpp) |
| Executable | `occupancy` |

`occupancy` consumes `/perception/points` and free-only `/perception/clearing_points` in `base_link`, optionally
`/stereo/points`, and the timestamped TF chain
from `map` to `base_link` plus the sensor mounting TFs. It publishes the rolling `/occupancy/local` grid in `map`;
`mapping:=full` also maintains and publishes `/occupancy/global`. The heartbeat reports OK while waiting for the
first cloud, WARN if received clouds cannot be used or updates subsequently stop, and OK while mapping.

The local grid uses ring-buffer indexing. Rays clear cells up to each hit and mark the endpoint occupied; a point
past `max_range` only clears to that range. Hit and miss log odds are applied at most once per cell per cloud, with
hits taking priority over crossing rays. The default saturation and miss values clear a previously saturated
obstacle in three updates when a clearing ray passes through it. The scan filter supplies unmasked no-return
beams as free-only rays, so their endpoints are cleared rather than marked occupied.

TF is evaluated at the cloud stamp, with interpolation and a configurable tolerance for the latest sample. Clouds
without the required transforms are dropped with a warning rather than using a guessed sensor pose. The mapper
rejects clouds older than the last integrated cloud across both sensors, resetting this ordering when ROS time
jumps backward or its time source changes. The mapper uses planar x/y and yaw; it assumes a level robot.

## Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `mapping` | `local` | `local` or `full` |
| `resolution` | `0.05` | metres per cell |
| `local_width`, `local_height` | `400`, `400` | rolling grid dimensions, cells |
| `max_range` | `10.0` | maximum clearing distance, metres |
| `hit_log_odds`, `miss_log_odds` | `0.85`, `-0.4` | confidence change per cloud |
| `min_log_odds`, `max_log_odds` | `-2.0`, `1.0` | confidence clamps |
| `stereo_enabled` | `false` | subscribe to `/stereo/points` |
| `lidar_frame`, `stereo_frame` | `lidar_link`, `stereo_left_camera_optical_frame` | TF sensor origins |
| `tf_tolerance` | `0.2` | maximum extrapolation from TF samples, seconds |
| `publish_period`, `global_publish_period` | `0.2`, `1.0` | local and global publication periods, seconds |
| `heartbeat_period` | `0.25` | seconds |
| `global_width`, `global_height` | `2000`, `2000` | full-map dimensions, cells |
| `global_origin_x_cells`, `global_origin_y_cells` | `-1000`, `-1000` | full-map lower-left origin, cells |
| `save_path` | `occupancy_map` | output file prefix, read at startup |

The default global geometry matches the bundled 100 m city map. In full mode the `std_srvs/Trigger` service
`/occupancy/save_map` writes a uniquely named `<save_path>.<id>.pgm` for each snapshot, then atomically replaces
`<save_path>.yaml` to reference the new image. Previous images are retained. The P5 image uses 0 for occupied,
254 for free and 205 for unknown, with rows from highest to lowest y. Saving fails without touching either file
until at least one global cell has been observed. Unknown regions stay unknown, so a city comparison requires
sufficient coverage.

## Running and testing

```bash
colcon build --packages-up-to delivery_bot_occupancy
colcon test --packages-select delivery_bot_occupancy
colcon test-result --verbose

# Standalone, with the other nodes supplying TF and point clouds:
ros2 run delivery_bot_occupancy occupancy --ros-args -p mapping:=full -p save_path:=/tmp/city
# In another terminal, after scans have arrived:
ros2 service call /occupancy/save_map std_srvs/srv/Trigger "{}"
```

In the stack launch, `mapping:=full` enables full mapping; `mapping:=true` retains local-only behavior and
`mapping:=false` disables the mapping stage. The tests exercise ray casting, confidence, rolling overlap,
timestamped TF composition, full-map publication and saving. The gtest `OccupancyGrid.ReportsScanUpdateTime` prints
the p99 and maximum time for 360-return, 20 m window grid updates. Unity ground-truth driving and comparison using `dbot-map
diff` are needed to establish the city-map agreement criterion.
