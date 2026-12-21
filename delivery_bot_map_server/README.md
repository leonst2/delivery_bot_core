# delivery_bot_map_server

Map server and map tools: own map format, latched /map and the LoadMap service.

| | |
| --- | --- |
| Card | [delivery_bot_core#12](https://github.com/leonst2/delivery_bot_core/issues/12) |
| Language | Python (rclpy) |
| Executable | `map_server` |

`map_server` publishes `/map` (`nav_msgs/OccupancyGrid`, reliable transient-local) and serves `/load_map`
(`delivery_bot_interfaces/LoadMap`). The `map_path` parameter and the service's `map_path` may name a YAML file, its
directory, or a map in `maps_dir` by name (`city`, `augsburg`, `augsburg_koe`, `augsburg_large`). If empty, no map is loaded until the service is called;
the heartbeat reports WARN. A failed load returns an error and leaves the previous map published.

### Chunked maps (delivery_bot_core#73)

A map whose `map.yaml` says `format: chunked` is held in square chunks, and only the part around the robot is
published at the fine resolution:

| Topic | Content |
| --- | --- |
| `/map` | The window: the 3 × 3 chunks around the robot's chunk. The robot's chunk and its 4 edge neighbours are the fine chunks; the 4 diagonal corners are the coarse map upsampled, so nothing near the robot is unknown only because it isn't loaded. Chunks outside the grid, or without a file, are unknown. For 50 m chunks at 0.05 m: 3000 × 3000 cells. |
| `/map/coarse` | The whole area at the coarse resolution (reliable transient-local), for the planner's long routes. Width 0 after a single map was loaded. |
| `/map/zones` | Only with a zone layer (`layers: [zones]`, see below): the zone window, the same geometry as `/map`, switched with it in the same worker call and published right before it. Cell values are the zone codes. |
| `/map/zones/coarse` | The zone layer's coarse map (same geometry as `/map/coarse`). Both zone topics are empty (width 0) after a map without zone layer was loaded, if they were published before. |

The window follows `map → base_link` from `/tf` (and `/initialpose`); before any pose it is centred on the chunk of
the map origin. It moves only once the robot is `chunk_hysteresis` m (default 1.0) past the border of its chunk.
Only then are the chunks entering the active set (the robot's chunk and its 4 edge neighbours) read from disk, and
the ones leaving it dropped, in the worker thread; heartbeats and the service keep running. The switch is
deterministic: the same poses give the same windows. The heartbeat names the window (`loaded augsburg, window
r03_c07`).

| Key of the index `map.yaml` | Meaning |
| --- | --- |
| `format` | `chunked` |
| `resolution`, `chunk_size` | fine resolution (m) and chunk edge (m), a whole number of cells |
| `rows`, `cols`, `origin` | chunk grid and its lower-left corner (yaw 0). Chunk `rRR_cCC`: row 0 south, col 0 west |
| `chunks`, `chunk_files` | folder and names of the chunk maps that exist (each a normal map YAML + PGM with its own origin) |
| `coarse`, `coarse_resolution` | the coarse map: a whole multiple of `resolution`, covering the grid exactly; each cell is the downsample of the fine cells (occupied if any, else unknown if any, else free) |
| `layers` | names of raw layers on the same grid (default none). `zones` is published, see below |

### Zone layer (delivery_bot_core#65, delivery_bot_sim#108)

With `layers: [zones]` the export holds `zones/chunks/rRR_cCC.{pgm,yaml}` and `zones/coarse.{pgm,yaml}`: the same
grid, resolution, origin and chunks as the map. A zone chunk without a file, and the area outside the grid, are 0. The
zone YAMLs say `mode: raw`: a cell's value is its pixel value, without thresholds or `negate`, and must be 0 ... 100.
The coarse zones were downsampled by the sim with "allowed wins", so narrow crosswalks stay open at 0.25 m.

| Code | Zone | Code | Zone |
| --- | --- | --- | --- |
| 0 | no data (no effect) | 6 | traffic island |
| 1 | ground | 7 | tram |
| 2 | street | 8 | meadow |
| 3 | sidewalk | 9 | water |
| 4 | marked crosswalk | 10 | bridge sidewalk |
| 5 | unmarked crosswalk | 11 | building |

The code table belongs to delivery_bot_sim (`ZoneCode`); more codes may follow (≤ 100). The costmap and the planner
turn the codes outside their `zones.allowed` (default 3, 4, 6, 10) into obstacles.
In the Augsburg map, code 7 marks the 3 m tram track beds (delivery_bot_sim trams session). They replace street, ground
and meadow cells only; sidewalks, crosswalks, islands and bridge sidewalks over the tracks keep their codes, so the
allowed area is unchanged. The occupancy layer is unchanged as well (the beds and rails lie below the obstacle band).

Parameters: `maps_dir` (default the package's `share/.../maps`), `map_frame` (`map`), `base_frame` (`base_link`),
`chunk_hysteresis` (1.0 m).

The reader supports 8-bit P2 and P5 PGM files, comments, `negate`, occupancy thresholds, a rotated origin and
`mode: raw` (`trinary`, the default, is the occupancy map). Image
row 0 is the highest grid y; ROS grid data starts at the lower left. Writing produces the agreed 0/254/205 P5 format
with `negate: 0`, `occupied_thresh: 0.65` and `free_thresh: 0.1`, or the raw values with `mode: raw` for a raw map.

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
delivery, heartbeat and service swaps including failure. The bundled city map is also tested. Chunked maps
(`test_chunked_map.py`, `test_map_server_node.py`): the index, the active set, loading on entry and dropping on exit,
the hysteresis, the window with its coarse corners, unknown outside the grid, loading by name, the window following TF
and the switch back to a single map. Zone layers (`test_map_data.py`, `test_chunked_map.py`, `test_map_server_node.py`):
`mode: raw`, the `layers` key, the zone window's geometry and its 0 fill, the publication order and the empty topics
after a map without zones.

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

`maps/augsburg/` holds the chunked map of the Augsburg section (delivery_bot_sim#103), exported from delivery_bot_sim
with *Tools > City > Export Occupancy Map* in chunked mode: 6 × 14 chunks of 50 m at 0.05 m (origin
(-350, -150)), and `coarse.pgm` at 0.25 m (2800 × 1200). Map data © OpenStreetMap contributors, ODbL 1.0. Don't edit
it by hand: re-import and export in Unity and replace the folder. `test_chunked_map.py` checks that every chunk
matches the coarse map.

`maps/augsburg_koe/` is the same section (same bbox, origin and grid) from a newer OSM snapshot (2026-12-21), made in
delivery_bot_sim with *Tools > City > New Map from GeoJSON* for its scene `AugsburgKoeSim`. The occupancy is identical to
`maps/augsburg`; the zone layer differs where OSM changed (5 chunks). Map data © OpenStreetMap contributors, ODbL 1.0.

`maps/augsburg_large/` is a larger Augsburg area of about 1479 × 1102 m (OSM snapshot of 2026-12-21, delivery_bot_sim scene
`Augsburg_largeSim`): 24 × 30 chunks of 50 m at 0.05 m with origin (-750, -600), its own map origin (48.3627 / 10.89751, so its
coordinates differ from `maps/augsburg`), and `coarse.pgm` at 0.25 m (6000 × 4800). About 1.4 GB uncompressed; git stores the
images compressed (about 26 MB). Map data © OpenStreetMap contributors, ODbL 1.0.
