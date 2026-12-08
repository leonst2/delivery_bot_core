# delivery_bot_scan_filter

Cleans the LiDAR scans and publishes obstacle points in base_link.

| | |
| --- | --- |
| Card | [delivery_bot_core#9](https://github.com/leonst2/delivery_bot_core/issues/9) |
| Language | C++ (rclcpp) |
| Executable | `scan_filter` |

## Topics

| Topic | Type | Direction | Frame |
| --- | --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | in | `lidar_link` |
| `/scan/filtered` | `sensor_msgs/LaserScan` (same beams; removed beams are `inf`, or `nan` with `removed_value: nan`) | out | `lidar_link` |
| `/perception/points` | `sensor_msgs/PointCloud2` (x, y, z, intensity as float32; only kept beams, z = lidar height) | out | `base_link` |
| `/perception/clearing_points` | `sensor_msgs/PointCloud2` (unmasked no-return endpoints, free-only) | out | `base_link` |
| `/heartbeat` | `delivery_bot_interfaces/Heartbeat` (WARN when `/scan` is silent for `stale_timeout`, or the lidar TF is missing) | out | |

The lidar pose comes from the direct TF `base_link` -> `lidar_link` on `/tf_static` or `/tf` (only x, y, z and yaw
are used). Until it exists the node uses `lidar_fallback_*` (the URDF mounting point). Scans in other frames are
rejected.

## Pipeline

Every stage can be configured and switched off on its own (`<stage>.enabled`). NaN, infinite and out-of-range beams
are dropped from the hit cloud. Positive infinity and readings at `range_max` denote no return; if unmasked, they
are published as clearing endpoints at the lesser of `range_max` and the configured `range.max`. NaN, negative
infinity, out-of-range readings and filtered hits never produce clearing rays.

1. **range**: extra `range.min` / `range.max` on top of the scan's limits.
2. **masks**: `masks.sectors_deg` = `[start0, end0, start1, end1, ...]`, counter-clockwise, lidar frame, may wrap
   around 180 deg. Example: hide the rear 20 deg: `[170.0, -170.0]`.
3. **footprint**: returns inside the chassis box (`footprint.x_min/x_max/y_min/y_max`, default the URDF box) grown by
   `footprint.padding` are hits on the robot itself.
4. **median**: a beam that differs from the median of its `median.window` valid neighbours by more than
   `median.abs_threshold + median.rel_threshold * median` is a spike. Slopes of oblique walls are not affected.
5. **isolation**: a beam needs `isolation.min_neighbors` valid beams within +-`isolation.window` whose points are
   closer than `isolation.distance + isolation.scale * arc length`. A lone beam (one-beam-wide thin object included)
   is removed.

The filter is a ROS-free library (`ScanFilter`), deterministic, without allocations once warm, and built without FMA
contraction. A 360-beam scan takes about 0.01 ms.

## Tests

```bash
colcon test --packages-select delivery_bot_scan_filter && colcon test-result --verbose
```

`test_scan_filter` has unit tests for every stage and the card's criteria (noise removal and loss rates on synthetic
scans, determinism, time per scan).

End to end, with Unity stopped (it would publish `/scan` too), start the node in one terminal:

```bash
ros2 run delivery_bot_scan_filter scan_filter
```

In another sourced terminal:

```bash
ros2 run delivery_bot_scan_filter synthetic_scan.py --scans 300
```

The script publishes noisy synthetic scans and prints PASS/FAIL for the criteria on `/scan/filtered` and
`/perception/points`.

The simulation's Docker Compose mounts the separate `delivery_bot_sim/ros2_ws/src` checkout, not another checkout of
`delivery_bot_core`. Build this checkout in an isolated container to test uncommitted changes. From this repository's
root in a WSL shell, with the simulation image built:

```bash
docker run --rm -it --network none \
  --mount "type=bind,source=$(pwd),target=/ws/src/delivery_bot_core,readonly" \
  --entrypoint bash delivery_bot_sim_ros:jazzy
source /opt/ros/jazzy/setup.bash
source /opt/ros2_rust/install/setup.bash
source /opt/ros_tcp_endpoint/install/setup.bash
cd /ws
colcon build --packages-up-to delivery_bot_scan_filter
colcon test --packages-select delivery_bot_scan_filter
colcon test-result --verbose
```
