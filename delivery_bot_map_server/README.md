# delivery_bot_map_server

Map server and map tools: own map format, latched /map and the LoadMap service.

| | |
| --- | --- |
| Card | [delivery_bot_core#12](https://github.com/leonst2/delivery_bot_core/issues/12) |
| Language | Python (rclpy) |
| Executable | `map_server` |

`map_server` publishes `/map` (`nav_msgs/OccupancyGrid`, reliable transient-local) and serves `/load_map`
(`delivery_bot_interfaces/LoadMap`). The `map_path` parameter may name a YAML file or its directory. If empty, no map
is loaded until the service is called; the heartbeat reports WARN. A failed load returns an error and leaves the
previous map published.

The reader supports 8-bit P2 and P5 PGM files, comments, `negate`, occupancy thresholds and a rotated origin. Image
row 0 is the highest grid y; ROS grid data starts at the lower left. Writing produces the agreed 0/254/205 P5 format
with `negate: 0`, `occupied_thresh: 0.65` and `free_thresh: 0.1`.

## CLI

After sourcing the workspace, run `ros2 run delivery_bot_map_server dbot-map` with one of:

```text
validate MAP
info MAP
crop MAP OUTPUT.yaml --x X --y Y --width WIDTH --height HEIGHT
downsample MAP OUTPUT.yaml --factor N
diff MAP OTHER [--show-cells]
render MAP OUTPUT.png [--grid-spacing N]
```

Crop coordinates are grid cells measured from the lower left; the origin is adjusted using its yaw. Downsample
marks a block occupied if any input is occupied, otherwise unknown if any input is unknown. Partial blocks beyond
an odd-sized map are unknown; the factor cannot exceed the largest dimension. Diff requires equal geometry,
prints the changed-cell count, and optionally lists
`x y: old -> new`. Render shows the grid and marks the map-frame origin in red when it is within the image.

## Tests

```bash
colcon build --packages-up-to delivery_bot_map_server
colcon test --packages-select delivery_bot_map_server
colcon test-result --verbose
```

Tests cover P2/P5 parsing, invalid maps, odd sizes, non-zero yaw, round trips, CLI operations, transient-local
delivery, heartbeat and service swaps including failure. The bundled city map is also tested.

## Maps

`maps/city/` holds the static map of the simulated city, exported from delivery_bot_sim with
*Tools > City > Export Occupancy Map*. Don't edit it by hand: change the city in Unity, export again and replace the
files.

| File | Content |
| --- | --- |
| `map.pgm` | 2000 × 2000 cells, 8 bit: 0 = occupied, 254 = free, 205 = unknown. Image row 0 is the highest y. |
| `map.yaml` | `resolution: 0.05`, `origin: [-50.0, -50.0, 0.0]` (lower-left cell corner), `negate: 0`, `occupied_thresh: 0.65`, `free_thresh: 0.1` |
| `tiles/tile_rRR_cCC.{pgm,yaml}` | 20 m tiles of the same map that contain obstacles, for the offline benchmark corpus (delivery_bot_core#26) |

- The map frame origin is the Unity world origin, axes ROS FLU (x = Unity +Z, y = Unity −X).
- A cell is occupied if static geometry reaches 0.08–0.6 m above the ground. That band covers the LiDAR plane
  (0.515 m) and low walls, while the 0.05 m curbs stay drivable. Moving objects are never in the map.
- `free_thresh` is 0.1, not the usual 0.25, because unknown (205) gives p = 0.196 and would otherwise read as free.
- `setup.py` installs the files into `share/delivery_bot_map_server/maps/city`.
