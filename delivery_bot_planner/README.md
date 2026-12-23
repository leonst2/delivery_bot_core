# delivery_bot_planner

Hybrid-A* path planner for the Ackermann robot (PlanPath action), with path smoothing, uniform resampling, path
metrics and the step segmentation the executive uses (Python module `delivery_bot_planner.steps`).

| | |
| --- | --- |
| Cards | [delivery_bot_core#17](https://github.com/leonst2/delivery_bot_core/issues/17) (planner, done), [delivery_bot_core#18](https://github.com/leonst2/delivery_bot_core/issues/18) (post-processing, done) |
| Language | C++ (rclcpp, rclcpp_action); Python for `delivery_bot_planner.steps` |
| Executable | `planner` |
| Libraries | `planner_core` (search, smoothing, resampling, metrics; no ROS), `planner_node` (the node, for in-process tests) |

## Interface

| Topic / action | Type | Direction | Notes |
| --- | --- | --- | --- |
| `/plan_path` | action `delivery_bot_interfaces/PlanPath` | server | One search at a time, on its own thread. Feedback: expanded nodes. |
| `map_topic` (default `/costmap/global`) | `nav_msgs/OccupancyGrid`, transient-local | in | The costmap (#14) once it exists; set `map_topic: /map` to plan on the static map. Origin yaw must be 0. |
| `coarse_map_topic` (default `/map/coarse`) | `nav_msgs/OccupancyGrid`, transient-local | in | A chunked map's whole area at 0.25 m (delivery_bot_core#73), for goals outside the `map_topic` window (see Algorithm). Width 0: no coarse map. Empty parameter: not subscribed. |
| `coarse_zones_topic` (default `/map/zones/coarse`) | `nav_msgs/OccupancyGrid`, transient-local | in | The coarse map's zone layer (delivery_bot_core#65): zone codes outside `zones.allowed` are lethal in the coarse costs. Width 0: no zones. Empty parameter (or no `coarse_map_topic`): not subscribed. |
| `zones_topic` (default `/map/zones`) | `nav_msgs/OccupancyGrid`, transient-local | in | The zone window (delivery_bot_core#65), the costmap's geometry: tells forbidden zone cells from obstacles at the start (see Start escape). Width 0: none. Empty parameter: not subscribed. |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | in | Only for starts with an empty `frame_id`: `map → … → base_link`, latest transforms. |
| `/plan` | `nav_msgs/Path` (`map`), transient-local | out | Every successful result, as in the result (see Paths). |
| `/heartbeat` | `delivery_bot_interfaces/Heartbeat` | out | 4 Hz on the steady clock. OK, also without a map (detail says so); WARN if a map was rejected. |

**Goals:** `start` with an empty `frame_id` means the current pose; otherwise `start` and `goal` must be in `map`
(else `ERROR_INVALID_START` / `ERROR_INVALID_GOAL`). `time_limit` ≤ 0 uses `default_time_limit`. Errors:
`ERROR_INVALID_START` / `ERROR_INVALID_GOAL` (in collision, except a start on forbidden zone cells only, see Start escape;
off the map, wrong frame, no TF), `ERROR_NO_PATH` (no
path, or no map received yet), `ERROR_TIMEOUT`. A cancelled goal ends as canceled.

**Paths:** every found path is smoothed, validated and resampled (see Post-processing). `nav_msgs/Path` has no driving
direction, so the result encodes it:

- The poses are spaced uniformly within each direction run (a stretch without a cusp), at most `path_resolution`
  apart. Both ends of every run are poses, so **at a cusp the pose appears twice**: split the runs there. The
  pose also appears twice where a route guide follows the kinematic part (see Route guide), so no step crosses into
  it (#84).
- The yaw is the robot heading: in a reverse run the poses move against it.
- Every run is at least `min_run_length` (0.25 m) long, unless the whole path is shorter (#43). A run of a few
  centimetres before a cusp is a step the robot can't drive: the step controller counts it as done within its 0.05 m
  tolerance without moving, and a re-plan from the same pose returns the same path. The executive also fails such
  steps (`min_step_progress`, #21), so the step controller itself is unchanged.

A path ends exactly on the goal when a Reeds-Shepp shot reaches it, otherwise within `goal_xy_tolerance` /
`goal_yaw_tolerance` (see below). The result also reports `cost` (of the final path), `length`, `max_curvature` and
`min_clearance` (a lower bound of the footprint's distance to the nearest obstacle); the node logs them with the shortest run, the
cost before smoothing and the smoothing time.

## Algorithm

Hybrid-A* over (x, y, heading bin, driving direction):

- **Motions:** the Ackermann primitives of `delivery_bot_geometry` (0.5 m arcs, 5 steering angles up to R_min =
  1.25 m, forward and reverse). Every motion is checked with the conservative swept check of `delivery_bot_collision`;
  the first motions from the robot's own pose and the end at the goal use its refinement, so the robot can leave a
  pose next to a wall.
- **Cost:** length, reverse length × `reverse_penalty`, `direction_change_penalty` per cusp, small penalties for
  steering and steering changes, plus the costmap cost along the motion (inflation keeps paths away from walls).
- **Heuristic:** `heuristic_weight` × max(8-connected Dijkstra distance from the goal, Reeds-Shepp length ignoring
  obstacles). The Dijkstra runs at map resolution for the footprint centroid (Dial's algorithm, a few ms for
  100 × 100 m at 0.1 m), with cells closer than the inscribed radius blocked, so it never squeezes through gaps
  narrower than the robot. Reeds-Shepp only within `rs_heuristic_radius` of the goal. Cached per goal cell.
- **Reaching the goal:** obstacle-checked Reeds-Shepp shots every `analytic_every` expansions and at every expansion
  within `analytic_radius`; lattice nodes within the goal tolerance. Both go into the open list as goal candidates with
  their full cost, so the search ends when the cheapest candidate is cheaper than everything still open. The shortest
  Reeds-Shepp word can contain a run of a few centimetres; then the shortest candidate without a run below
  `min_run_length` (counting the motion that reached the node) is taken instead. Lattice motions are whole 0.5 m
  primitives, so the search itself never makes short runs.
- **Determinism:** the open list is ordered by (f, h, insertion order), no hash-table order reaches the result, and
  everything is built with `-ffp-contract=off`: the same inputs give a byte-identical path, on ARM64 and x86_64.
- **Re-plans (the route is planned once per goal, delivery_bot_core#67):** if the goal is unchanged and the robot is
  within 0.3 m and 15° of the previous path, the node joins the robot's pose to that path 1.5–5 m ahead (short
  cusp-free Reeds-Shepp curve, never past the next cusp or the goal) and keeps the rest unchanged: a kept path isn't
  smoothed again, so the route doesn't drift. Only its first `reuse.check_window` m are collision-checked on the
  current map; obstacles further on are checked once the robot gets close. A map update alone doesn't drop the
  route. Otherwise it searches from scratch. The result says which: `reused`, or `replan_reason` (`first plan`,
  `goal changed`, `off the path (d m, a deg)`, `blocked d m ahead`, `at a cusp`, `at the goal`, `no join`), and the
  node logs every search with its reason.

- **Chunked maps (delivery_bot_core#73):** `/costmap/global` then covers only the map server's window (3 × 3 chunks
  of 50 m around the robot). A goal in the window is searched there as before. For a goal outside it, or a search in
  the window that finds no path, the planner uses the coarse map: its static costs (obstacles lethal, inflation as
  the costmap computes it, `coarse.*` parameters) with the fine window laid over them, each coarse cell inside the
  window replaced by its fine cells (lethal if any is, else unknown if any is, else the highest cost). Coarse lethal
  cells cover every fine one, so a route found there is also free on the window. The coarse map's collision checker
  is built once per coarse map (with the costs), its distance field capped at a little more than any check reads; a
  plan recomputes the distances only within that cap around the window (`coarse_route.hpp`). Building it per plan
  took over a second on the 6000 × 4800 cells of `augsburg_large`, so every plan there timed out. The route guide
  reads the overlay through a `RouteMap`, which holds only the recomputed cells and reads the rest from the coarse
  checker, and the route search keeps its per-cell scratch memory (`RouteWorkspace`) between plans and resets only
  the cells it reached. Copying the overlaid checker and a fresh distance per cell cost about 0.3 s each per plan on
  the 8000 × 7200 cells of `augsburg_oldtown`, and under load a plan missed the 1 s limit; now a re-plan there takes
  about 0.2 s, in proportion to the window and the route. The failure log line gives the overlay and total time.
- **Route guide (delivery_bot_core#65):** the coarse map only gives a 2D route; Hybrid A* runs only in the window.
  A kinematic search over the whole coarse map got trapped by hard zones far from the robot (2 m sidewalks, jogs at
  side-street mouths) that the 2D heuristic doesn't see: 24 s for a 334 m Augsburg route, timeouts for longer ones.
  The route (`route_guide.hpp`) is an 8-connected A* (Dial's buckets, octile heuristic) from the goal on the coarse
  overlay for the footprint centroid (cells blocked as in the heuristic), each step's length weighted with 1 + `cost_weight` × cell cost / 100 so
  it keeps to the middle of inflated sidewalks, descended from the start with a fixed neighbour order. No route:
  `ERROR_NO_PATH`. The subgoal is the farthest route point, before the route first leaves the window, that lies
  `route_guide.window_margin` inside the window edge (at most a quarter of the window's smaller side) and at least
  `reuse.check_window` along the route; its heading is the route direction over 2 m, and the point is walked back
  cell by cell until that pose is collision-free on the window. Hybrid A* runs from the start to it (usual goal
  tolerance); a failed search is retried 5 m further back, three subgoals in all. The result is the kinematic path
  followed by its end pose once more and the rest of the route as poses (route headings, same spacing, no
  kinematics), so `/plan` shows the whole route. The repeated pose ends the kinematic part's last run as a cusp
  would: a step across it would fail the step controller's reference check (the route's yaws don't match its
  motion, #84); `length` covers both, `cost`, `max_curvature` and `min_clearance` the kinematic part. The executive
  moves only one step per plan, so it only drives the kinematic part: the node keeps where that part ends (not in the
  message), and a kept route is dropped (`route guide ahead (d m kinematic)`) once less than
  `route_guide.min_kinematic_ahead` of it is left ahead of the robot (at least `reuse.check_window` plus the farthest
  join, 10 m), so the check window and the join always lie on it. `route_guide.enabled: false` restores the
  whole-map Hybrid A* on the coarse overlay.
- **Reroutes (delivery_bot_core#77):** the 2D route only knows the footprint clearance, so it can go through a
  passage the 1.25 m turning radius can't drive (a tight bend, a jog at a side-street mouth). Then every subgoal
  fails, and without a reroute every replan would take the same route until the executive gives up. When all
  attempts end in no path, the route guide blocks a `route_guide.block_radius` disk of route cells around the first
  route point past the farthest one a fine search came closest to (`PlanResult::closest`, the expanded node with the
  smallest heuristic; nearest route point, first on a tie; for a search that expanded nothing because its heuristic
  found no way, the first route point narrower than the heuristic's clearance on the fine map, else its subgoal; the
  farthest over the attempts), computes the route again and retries, `route_guide.max_reroutes` times per plan, so a plan runs
  up to `attempts` × (1 + `max_reroutes`) fine searches (9 by default) within its time limit. The radius is at least
  the coarse cell diagonal (0.35 m at 0.25 m), below which a disk closes only a cell or two. No disk within the radius
  of the start or the goal (it would close them off). The deadline and the cancel are checked before each reroute; a
  plan stopped there keeps the disks its finished searches found, while a search that times out adds none.
  The node keeps the disks per goal (equal within 1e-6, as the reuse check) and passes them to every later plan to
  it, so replans don't go back to the passage. They accumulate over the plans to a goal, up to
  `route_guide.max_blocked` (the oldest go first); a new goal (an accepted request) and a new coarse map or zone layer
  clear them, and disks found on a coarse map that was replaced during the search are dropped. If the kept disks close
  every route (the passages they closed are all that is left, or a disk outlived what blocked it), the plan runs once
  more without them and the node drops them. The disks only change the 2D route: an in-window goal whose fine search
  fails falls through to the route guide like any other and gets the same disks and reroutes; the reuse check and
  in-window goals the fine search reaches are unchanged.
- **Zones (delivery_bot_core#65):** routes stay on sidewalks and cross streets only at marked crosswalks. In the window
  the costmap has made the forbidden zones lethal already (`/costmap/global`). The coarse costs do the same with
  `/map/zones/coarse`: cells of a code outside `zones.allowed` (not 0, "no data") are lethal before the inflation, as
  in the costmap. The coarse costs are recomputed when the coarse map or its zones arrive, once both have the same
  geometry (until then the previous costs stay). The sim downsampled the coarse zones with "allowed wins", so narrow
  crosswalks stay open at 0.25 m. If the allowed zones don't connect start and goal, the result is `ERROR_NO_PATH`.
  Both also carry the costmap's zone clearance band (delivery_bot_core#85, `coarse.zones.clearance.*` for the coarse
  costs), so paths keep the footprint off zone borders where there is room. Reeds-Shepp shots farther from the goal
  than `analytic_radius` may not pass cells of `far_shot_max_cost` (90, the band's cost) or more: under the weighted
  heuristic a straight shot along a border was still cheaper than the open nodes' estimates, so it won despite the
  band. Near the goal, and for the lattice motions, the band is only a cost.
  The executive also moves goals out of forbidden zones before it plans, and checks every step against the zone
  layer before the robot drives it (delivery_bot_core#66, see its README).
- **Start escape:** paths may still come close to a zone border where the passage is narrow, so after a step with a few cm of tracking
  error the padded footprint can overlap forbidden zone cells: the start is in collision and every replan would fail
  with `ERROR_INVALID_START`. If every obstacle cell under the start's footprint is a forbidden zone cell on
  `zones_topic` (and the footprint stays inside the map), the search runs once with the forbidden zone cells under
  the footprint grown by `start_escape.band` lowered to the highest non-lethal cost: the robot can leave them, also
  along a border it lies over (every motion along it touches new cells of the same row, so exempting only the touched
  cells isn't enough), but they stay expensive and no other zone cell opens. The log names the start and the cells
  (`PlanPath: start (x, y, yaw) on N forbidden zone cell(s), first at (x, y) cost 100 zone 8: start escape ...`).
  A start on any other obstacle, outside the map or without a matching zone window stays `ERROR_INVALID_START`, and
  the log says why (`PlanPath: invalid start (x, y, yaw): the footprint overlaps 1 obstacle cell(s), first at ...`).
  The escape builds a second collision checker for the window (about 0.2 s for 3000 × 3000 cells), only for such
  starts. The executive's step check exempts the same cells (`zones.escape_band`, keep it equal).

## Post-processing

- **Smoothing** (`smoothing.hpp`): analytic shortcuts. From each waypoint (segment boundary), the farthest shortest
  Reeds-Shepp curve (Dubins without reverse) to a waypoint at most `smooth.window` segments ahead replaces the stretch
  between them if it lowers the planner's cost (junction penalties included) and passes the swept check, refined at the
  path's start and end as in the search. Up to `smooth.passes` passes. The curves only use 0 and ±1/R_min, so the
  curvature limit holds exactly, the result is still constant-curvature segments (re-plan reuse works on it), and the
  start and end poses don't move. A cusp only goes away when the path without it is cheaper. A shortcut that would
  leave a run below `min_run_length` around it is not taken.
- **Validation** (`path_metrics.hpp`): |κ| ≤ 1/R_min, no run shorter than `min_run_length`, and the refined swept check
  over the whole path. The node falls
  back to the unsmoothed path with a WARN if the smoothed one fails (it shouldn't: every shortcut is checked).
- **Resampling** (`resample.hpp`): uniform per direction run, as described under Paths.
- **Steps** (`delivery_bot_planner/steps.py`, for the executive #21): `segment(path, start_s, step_size)` returns a
  `Step` with the step's `nav_msgs/Path`, `start_s`, `end_s` and `direction`. The step is exactly `step_size` long
  along the path's poses, or shorter at the end of its run, and never crosses a cusp; a `start_s` on a cusp belongs to
  the run after it. `None` at the end of the path. Arc lengths are measured along the 5 cm chords (3 µm shorter than
  the arc per chord on R_min arcs).

## Parameters

| Parameter | Default | |
| --- | --- | --- |
| `map_topic` | `/costmap/global` | |
| `map_frame`, `base_frame` | `map`, `base_link` | |
| `default_time_limit` | 1.0 s | when the goal's `time_limit` is ≤ 0 |
| `path_resolution` | 0.05 m | spacing of the result poses |
| `occupied_threshold`, `unknown_is_lethal` | 65, true | which cells are obstacles (`delivery_bot_collision`) |
| `footprint.{x_min,x_max,y_min,y_max,padding}` | −0.085, 0.575, −0.27, 0.27, 0.05 m | URDF chassis box |
| `sweep_step` | 0.05 m | swept-check spacing |
| `xy_resolution`, `yaw_bins` | 0.25 m, 72 | search lattice |
| `wheelbase`, `min_turning_radius`, `primitive_length`, `steering_count`, `allow_reverse` | 0.49 m, 1.25 m, 0.5 m, 5, true | primitives |
| `reverse_penalty`, `direction_change_penalty` | 2.0, 4.0 m | |
| `steering_penalty`, `steering_change_penalty`, `cost_weight` | 0.05, 0.2, 1.0 | |
| `heuristic_weight` | 1.5 | |
| `goal_xy_tolerance`, `goal_yaw_tolerance` | 0.2 m, 0.1 rad | |
| `min_run_length` | 0.25 m | shortest direction run of a path (> the step controller's 0.05 m tolerance, ≤ one primitive) |
| `smooth.enabled`, `smooth.window`, `smooth.passes` | true, 24, 3 | smoothing |
| `reuse.check_window` | 5.0 m | stretch of a kept route that must be collision-free (from the robot) |
| `coarse_map_topic` | `/map/coarse` | coarse map of a chunked map; empty: none |
| `coarse.occupied_threshold`, `coarse.inflation.radius`, `coarse.inflation.decay` | 65, 1.0 m, 3.0 1/m | the coarse map's costs; keep them equal to the costmap's `occupied_threshold` and `inflation.*` |
| `coarse.zones.clearance.cost`, `coarse.zones.clearance.full_distance`, `coarse.zones.clearance.radius` | 90, 0.5 m, 0.7 m | the coarse costs' zone clearance band; keep it equal to the costmap's `zones.clearance.*` |
| `far_shot_max_cost` | 90 | Reeds-Shepp shots farther than `analytic_radius` from the goal may not pass costmap cells this expensive (1 ... 100; 100: no limit) |
| `coarse_zones_topic` | `/map/zones/coarse` | zone layer of the coarse map; empty: none |
| `route_guide.enabled` | true | goals outside the window: 2D route on the coarse map, Hybrid A* only in the window (false: Hybrid A* on the coarse map) |
| `route_guide.window_margin` | 10.0 m | the subgoal's distance to the window edge |
| `route_guide.min_kinematic_ahead` | 20.0 m | a kept route needs this much kinematic path ahead of the robot (at least `reuse.check_window` + 5 m) |
| `route_guide.max_reroutes` | 2 | every subgoal failed: route around the failing passage this many times per plan (0: never) |
| `route_guide.block_radius` | 2.0 m | radius of the disk of route cells blocked around that passage (at least the coarse cell diagonal) |
| `route_guide.max_blocked` | 8 | disks the node keeps per goal (the oldest go first) |
| `zones.allowed` | `[3, 4, 6, 10]` | zone codes the robot may drive on (sidewalk, marked crosswalk, traffic island, bridge sidewalk); keep it equal to the costmap's `zones.allowed` |
| `zones_topic` | `/map/zones` | zone window for the start escape; empty: none (a start on lethal cells is invalid) |
| `start_escape.band` | 0.1 m | a start on forbidden zone cells may leave the zone cells this close around its footprint; keep it equal to the executive's `zones.escape_band` |

## Tests and tuning

`colcon test --packages-select delivery_bot_planner`:

- `test_planner_core`: resampling (uniform runs, repeated cusp poses, heading); metrics and validation; smoothing
  (straight unchanged, lattice zig-zag, S-bend between walls, U-turn keeps its cusps, start next to a wall, deterministic,
  forward-only uses Dubins); heuristic; the card's mock maps (open field, L-corner corridor, U-turn dead end, parking bay,
  narrow gap, enclosed goal) with every path checked for its endpoints, collisions (refined swept check) and
  curvature ≤ 1/R_min; errors, time limit, cancellation; byte-identical paths across runs and instances; re-plan reuse
  and its fallbacks; the planar TF chain; and the benchmark below.
  The route guide (`test_route_guide.cpp`): 2D routes (exact ends, unreachable, middle of a costly corridor), route
  poses, a 2 m strip with a jog the robot can't pass 150 m away (the whole-map search fails after its 1 s, the route
  guide plans in the window in a few thousand expansions, collision-free, deterministic), a retried subgoal, and the
  reroutes: two corridors where the shorter has a bend tighter than the turning radius (every subgoal on it fails, the
  reroute goes through the other; the kept disk routes there at once; deterministic), no reroute when the first route
  works, the end after `max_reroutes`, no disk next to the start or after a timeout, kept disks that close every
  route dropped, blocked disks in `route_2d` (the start's cell stays open), the per-goal disks (a new goal or coarse
  map clears them, at most `max_blocked`), and `PlanResult::closest`.
- `test_planner_node`: the node in-process (no map, plan and `/plan` with uniform spacing and the metrics, start from
  TF, wrong goal frame, a goal outside the window with the route guide (to the goal, `length` with the route, the
  repeated pose before the route guide and every step before it passing the step controller's reference check (#84), a
  kept route dropped near the end of its kinematic part), a coarse route blocked by a street (`ERROR_NO_PATH`) and through a
  crosswalk, the route guide's blocked passages (kept for the goal, cleared by a new coarse map)).
- `test_steps` (pytest): `segment` on straight, S-curve and U-turn paths: exact step lengths, shorter last piece of a
  run, never across a cusp, reverse direction, start mid-path and on a cusp, end of path, the `nav_msgs` wrapper; every
  step the executive builds (first and joined steps, from any pose of a planned path) passes a port of the step
  controller's reference check, the Augsburg steps into the route guide of #84 don't.

**Benchmark** (`test_benchmark.cpp`, standing in for the #26 corpus): four city-like 100 × 100 m maps at 0.1 m (blocks,
8 m streets, parked cars, clutter), 100 street-to-street queries with headings along the street (either direction,
±25°) and at least 0.1 m clearance; every path is also smoothed and validated, and the time includes the smoothing.
Release on arm64: median 55 ms, p95 0.68 s, no failures; smoothing median 9 ms, p95 34 ms, cost −7 % (median). The
test asserts on every machine that the search work stays put: expansions p95 ≤ 30500 and total ≤ 800000 (measured
27656 / 726799 on arm64, 27661 / 726841 on x86_64). Outside CI it also asserts p95 < 1 s in optimised builds, scaled
up (at most 2×) on machines that check poses more slowly than a reference about 20 % faster than the x86_64 CI
runner, and smoothing p95 < 100 ms with the same scaling; on a machine more than 2× slower the timing is only logged.
In CI (`CI` set) the timing is only logged: shared runners slowed the planning by up to 2.3× while the pose-check
probe saw 1.65×, so no scaling made it reliable. With uniformly random headings (goals across the street next to a
parked car) p95 is about 0.66 s.

How the defaults were chosen: at weight 1.0 the search explored tens of thousands of nodes per query (1–2 s and more),
because the heuristic doesn't know about manoeuvres in tight streets; traces showed 60–70 % of the expansions within
5 m of the goal, where exact Reeds-Shepp shots next to parked cars nearly always collide. The goal tolerance, the
centroid heuristic, weight 1.5 and the coarser 0.25 m lattice fixed the tail; inlining the geometry and grid helpers
and Dial's algorithm made it fast. Weight 1.2 gives ~5 % cheaper paths but times out on ~10 % of the queries; a
cusp penalty of 4 m halves the cusps of 3 m at little cost in time.

## Known limitations

- Smoothed paths are still constant-curvature arcs (the shortcuts use 0 and ±1/R_min, i.e. full lock in turns): the
  steering jumps where arcs meet. The step controller (#19) limits the steering rate.
- Weighted A* returns a path within 1.5× of the cheapest, not the cheapest.
- Planning on `/costmap/global` needs #14; until then set `map_topic: /map` (needs #12) or the node waits for a map.
