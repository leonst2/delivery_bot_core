# delivery_bot_costmap

Layered costmap: the global costmap over the whole static map and a rolling local costmap around the robot, from the
static map, the sensed obstacles and the predicted paths of tracked obstacles.

| | |
| --- | --- |
| Card | [delivery_bot_core#14](https://github.com/leonst2/delivery_bot_core/issues/14) |
| Language | C++ (rclcpp), plus the ROS-free library `delivery_bot_costmap` (`Costmap2D`) |
| Executable | `costmap` |

## Topics and service

| Name | Type | Direction | Notes |
| --- | --- | --- | --- |
| `/map` | `nav_msgs/OccupancyGrid` (transient-local) | in | static layer; origin yaw must be 0. With a chunked map (delivery_bot_core#73) it is the window around the robot, so `/costmap/global` covers only that window (150 × 150 m); a new window rebuilds the static layer and re-applies the newest observation and tracks, so the obstacle layer stays. |
| `/map/zones` | `nav_msgs/OccupancyGrid` (transient-local) | in | zone layer (delivery_bot_core#65): zone codes with `/map`'s geometry, from the map server's zone layer. Width 0: none. Not subscribed with `zones.enabled: false` |
| `/occupancy/local` | `nav_msgs/OccupancyGrid` (`map`) | in | obstacle layer, the newest rolling window (#13) |
| `/tracked_obstacles` | `delivery_bot_interfaces/TrackedObstacleArray` (`map`) | in | prediction layer (#11) |
| `/perception/points`, `/stereo/points` | `sensor_msgs/PointCloud2` | in | stamps only, for the update barrier (stereo with `stereo_enabled`) |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | in | `map → base_link` for the local window |
| `/costmap/global` | `nav_msgs/OccupancyGrid` (`map`, transient-local) | out | the static map's geometry; read by the planner (#17) |
| `/costmap/local` | `nav_msgs/OccupancyGrid` (`map`, transient-local) | out | `local_size` square around the robot, an exact cut-out of the global costmap |
| `/costmap/update` | `std_srvs/Trigger` | service | rebuilds both costmaps, see below |
| `/heartbeat` | `delivery_bot_interfaces/Heartbeat` | out | WARN for a rejected map, `/map/zones` not matching `/map`, or a failed update, otherwise OK (also without a robot pose) |

## Cost levels

0 = free … 100 = lethal, −1 = unknown. Layers are combined by maximum, and a known value wins over −1.

| Layer | Cost |
| --- | --- |
| Static | `/map` cells ≥ `occupied_threshold` → 100, other known cells → 0, unknown → −1 |
| Zones | `/map/zones` cells whose code is neither 0 (no data) nor in `zones.allowed` → 100, before the inflation, so the inflation pushes paths to the middle of the allowed zones (sidewalks, crosswalks). Part of the static layer and its cache |
| Obstacle | `/occupancy/local` cells ≥ `occupied_threshold` → 100, other known cells → 0. Free cells never clear another layer's obstacle. Outside the window only the static map counts |
| Prediction, disc | 100 within `radius + k_sigma · σ_max` of a track (σ_max² = largest eigenvalue of its position covariance) |
| Prediction, corridor | the same radius swept to `predicted_position`: `cost_start` at the track, falling linearly to `cost_end` at the prediction. Not for tracks slower than `stationary_speed` |
| Inflation | around every lethal cell: ≤ 99, falling exponentially (`inflation.decay`) to 0 at `inflation.radius` (`delivery_bot_collision` inflation with inscribed radius 0) |
| Zone clearance | around forbidden zone cells only (delivery_bot_core#85): `zones.clearance.cost` (90) up to `zones.clearance.full_distance` (0.5 m, from the zone cell centres), falling linearly to 0 at `zones.clearance.radius` (0.7 m); combined with the inflation by maximum. Part of the static layer and its cache |

Only real obstacles, and the forbidden zones, are lethal. The planner's footprint check decides about collisions, so `common.yaml` sets the
planner's `occupied_threshold` to 100. Inflation and corridors only add path cost. When to wait for a crossing
obstacle stays with the executive's yield check.

### Zones (delivery_bot_core#65)

The zone codes are delivery_bot_sim's (see the map server README): 3 sidewalk, 4 marked crosswalk, 6 traffic island
and 10 bridge sidewalk are allowed by default; streets (2), unmarked crosswalks (5), buildings (11) and the rest are
not. The zones apply only while `/map/zones` has `/map`'s geometry (origin, resolution, size). The map server publishes
the zone window right before the map window, but they may arrive in either order: until the matching one arrives the
previous costs stay (heartbeat WARN `waiting for /map/zones matching /map`), and the static layer is rebuilt once
both match. A map without zone layer (no `/map/zones`, or width 0) has no zone costs.

The zone clearance band (delivery_bot_core#85) keeps paths off zone borders. The planner samples the costmap at the
footprint centroid, which is 0.32 m from the padded footprint's sides. The inflation alone costs only about 35 there,
against about 17 at 0.2 m clearance, which is less than a path along the middle of a gently curved sidewalk pays in
steering. Smoothed paths and Reeds-Shepp shots therefore grazed the border (planner log `min clearance 0.000 m`). With
the band, the centroid pays 90 within 0.5 m of a zone (footprint clearance below about 0.15 m), and nothing extra from
0.7 m on (0.35 m), so a 2 m sidewalk is driven in its middle. The band never becomes lethal: a passage narrower than
the band stays plannable, only at a higher cost, and the executive's goal snapping (#76) is unaffected. Cost 0 turns
it off. Keep it equal to the planner's `coarse.zones.clearance.*`.

## `/costmap/update`

It returns once both costmaps include every observation received before the call. The barrier is the newest
perception cloud stamp at the call. The update waits (at most `update_timeout`) until `/occupancy/local` and
`/tracked_obstacles` carry a stamp ≥ the barrier. Occupancy stamps its grid with the last integrated cloud, and the
tracker stamps each array with its cloud.

| Case | Response |
| --- | --- |
| Both have caught up | `success: true`, `updated in … ms` |
| No perception received yet | updates from what exists: `success: true`, `… (no perception received yet)` |
| No `/map` | `success: false`, `no /map` |
| Timeout | `success: false`, `timed out waiting for /occupancy/local, /tracked_obstacles` (the late ones) |

The executive (#21) calls it in its UPDATE_MAP phase, and fails the goal after `max_replan_failures` failed updates in
a row. A cloud stamped earlier than the previous one (a sim reset) clears the barrier state. `update_period > 0`
also rebuilds the costmaps periodically, without the barrier.

## How the update stays fast

The static layer and its inflation are computed once per `/map` (about one distance transform of the whole map) and
cached. An update copies the cache and re-inflates only the region the observation window and the track discs can
reach. The inflation of a union of obstacles is the maximum of their inflations, so this is exact, which
`RegionalUpdateMatchesFullRecomputation` checks. The cost of an update depends on the window size, not on the map
size. The `Performance` gtests print the times. The limits are < 50 ms global (100 × 100 m at 0.1 m, also asserted for
the city's 0.05 m and a chunked map's 150 × 150 m window at 0.05 m) and < 5 ms local, asserted in optimised builds
outside CI. A window switch costs the static layer once (`GlobalUpdateOfAChunkedMapWindow` prints it).

## Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `occupied_threshold` | `65` | map and occupancy values ≥ this are obstacles |
| `zones.enabled`, `zones.allowed` | `true`, `[3, 4, 6, 10]` | subscribe `/map/zones`; the zone codes the robot may drive on. Keep `zones.allowed` equal to the planner's |
| `zones.clearance.cost`, `zones.clearance.full_distance`, `zones.clearance.radius` | `90`, `0.5`, `0.7` | the zone clearance band (0 ≤ cost ≤ 99, 0 ≤ full distance < radius, m); keep it equal to the planner's `coarse.zones.clearance.*` |
| `inflation.radius`, `inflation.decay` | `1.0`, `3.0` | m where the inflation cost reaches 0; 1/m decay |
| `prediction.k_sigma` | `2.0` | disc growth per σ of the position uncertainty |
| `prediction.cost_start`, `prediction.cost_end` | `90`, `20` | corridor cost at the track and at its prediction (1 ≤ end ≤ start ≤ 99) |
| `prediction.stationary_speed` | `0.2` | m/s; slower tracks get no corridor |
| `local_size` | `10.0` | m, side of the local costmap |
| `update_timeout` | `2.0` | s (steady clock) an update waits for the barrier |
| `update_period` | `0.0` | s; > 0 enables periodic updates |
| `wait_for_tracks` | `true` | include `/tracked_obstacles` in the barrier |
| `stereo_enabled` | `false` | also take `/stereo/points` stamps (match the occupancy node) |
| `map_frame`, `base_frame` | `map`, `base_link` | |
| `heartbeat_period` | `0.25` | s |

## Library

`delivery_bot_costmap::Costmap2D` (`costmap2d.hpp`) has `set_static_map(map, zones)`, `update(observation, tracks)`, `global()`
and `local(x, y, size)`. It has no ROS dependency, so the planner and the controller can link it
(`delivery_bot_costmap::delivery_bot_costmap`) and use it in-process. The layers are in `layers.hpp` and the update
barrier is in `update_barrier.hpp`.

## Testing

```bash
colcon build --packages-up-to delivery_bot_costmap
colcon test --packages-select delivery_bot_costmap && colcon test-result --verbose
```

- gtests: each layer (also the zone layer and its clearance band) and the combination, inflation, the regional update against a full recomputation, the window,
  the barrier, and the performance.
- `test_node.py`: the node against fake `/map`, occupancy, tracks and TF, including an update that waits for the
  barrier and one that times out; forbidden zones, the wait for matching zones, and a map without zone layer.
