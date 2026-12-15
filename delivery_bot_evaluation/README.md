# delivery_bot_evaluation

Evaluation: metrics recorder, scenario runner and benchmarks, report generator, offline CI benchmarks and record/replay
harness. The metrics recorder (#23) is implemented. The scenario runner, the reports, the benchmarks and the
record/replay harness (#24–#27) are not started.

| | |
| --- | --- |
| Card | [delivery_bot_core#23](https://github.com/leonst2/delivery_bot_core/issues/23) (metrics recorder) – [#27](https://github.com/leonst2/delivery_bot_core/issues/27) |
| Language | Python (no stack node: `stack.launch.py` doesn't start it) |
| Executable | `metrics_recorder` |
| Modules | `events` (messages → plain records), `geometry`, `runs` (run segmentation), `matching` (tracks ↔ truth), `metrics` (the formulas), `report` (JSON + schema), `evaluator` (the engine), `cpu` (`/proc`), `recorder` (node and bag reader) |

## Metrics recorder

Computes the metrics of every navigation run against the simulation's ground truth. It writes one JSON file per run
and publishes a live summary. It uses ground truth, so it is evaluation only: the stack never reads these topics.

```bash
# live, next to the stack and the simulation
ros2 run delivery_bot_evaluation metrics_recorder --ros-args -p use_sim_time:=true -p output_dir:=/tmp/eval
# from a recording of the same topics: the same reports, without CPU time
ros2 run delivery_bot_evaluation metrics_recorder --bag <bag dir> --output-dir /tmp/eval [-p match_gate=1.5 ...]
```

### Topics

| Topic | Type | Use |
| --- | --- | --- |
| `/grid_step/state` | `delivery_bot_interfaces/GridStepState` (transient-local) | run boundaries, outcome, counters, state times |
| `/ground_truth/odom` | `nav_msgs/Odometry` | true pose (map → base_link), the reference of almost every metric |
| `/ground_truth/dynamic_objects` | `delivery_bot_interfaces/TrackedObstacleArray` | true cyclists: clearance, tracking |
| `/sim/collisions` | `delivery_bot_interfaces/CollisionEvent` | collisions |
| `/pose` | `geometry_msgs/PoseWithCovarianceStamped` | localization error |
| `/odom` | `nav_msgs/Odometry` | odometry drift |
| `/plan` | `nav_msgs/Path` | planned length, cross-track error |
| `/tracked_obstacles` | `delivery_bot_interfaces/TrackedObstacleArray` | tracking |
| `/drive_cmd` | `delivery_bot_interfaces/AckermannCommand` | counted only (input check) |
| `/map` | `nav_msgs/OccupancyGrid` (transient-local) | static clearance, when a map server publishes one. A chunked map's window moves (delivery_bot_core#73): the last 16 windows are kept, and each truth sample uses the newest one that contains it. |
| `/evaluation/live` (out) | `std_msgs/String` | JSON summary of the active run and the last report, 1 Hz |

All inputs are subscribed reliable (`/grid_step/state` and `/map` transient-local).

### Runs

A run starts at the HALT that the executive enters for a new goal (`detail` = `new goal`, `delivery_bot_executive`
`loop.py`). It ends at the first of:
- DONE (`done`)
- FAILED (`failed`)
- IDLE (`cancelled`)
- the next new goal (`preempted`)
- state stamps jumping back by more than 1 s (`clock_reset`, a sim reset)
- `run_timeout_s` after the start (`timeout`)
- the end of the input (`incomplete`)

States outside a run are ignored: the latched state of an earlier run, or a run that was already under way when the
recorder started. The result of the `NavigateToGoal` action is a service response, so a passive recorder can't see
it. The state stream carries the same counters.

### Metrics

Every metric uses the events between run start and run end. Samples come from the message header stamps, never from
the receive time. "Truth at t" is `/ground_truth/odom` interpolated at t (linear position, shortest-arc yaw), and
only between samples at most `interpolation_gap` apart. A metric without data is `null` and adds an entry to `notes`.

| Metric (JSON) | Formula |
| --- | --- |
| `success` | the run ended in DONE **and** the true final position is within `goal_tolerance` of the goal |
| `goal_error_m` | distance from the truth at run end to the goal |
| `time_to_goal_s` | run end − run start (for every outcome) |
| `path.driven_m` | arc length of the truth samples in the run |
| `path.planned_m`, `path.ratio` | length of the first `/plan` in the run; `driven_m / planned_m` |
| `steps`, `replans`, `yields` | `step_index`, `replans`, `yields` of the run's last state |
| `yield_time_s` | total time in YIELD (a state lasts until the next state, the last one until run end) |
| `planning_time` | per stretch of consecutive PLAN states, its duration: count, mean, max. This is the executive's view, so it includes the action round trip. |
| `step_length` | per MOVE_ONE_STEP: the truth arc length from entering it until the loop leaves the HALT that follows, when the robot has stopped (coasting included), minus `step_size`. Count, mean, RMS, max abs. The run's final step is left out, because the executive cuts it to the remaining distance. |
| `cross_track` | for every truth sample during MOVE_ONE_STEP: distance to the newest `/plan` polyline. Count, RMS, max |
| `clearance.dynamic_min_m` | min over `/ground_truth/dynamic_objects` messages: distance from the robot footprint at the true pose to each object's centre, minus its radius. Negative = overlap |
| `clearance.static_min_m` | min over truth samples: footprint to the nearest occupied `/map` cell (centre minus half a cell), capped at `clearance_search`; `null` without a map |
| `collisions` | `/sim/collisions` events. Contacts with the same object less than `collision_merge` apart count as one. Count, and per (object, tag) |
| `localization` | per `/pose` message: distance and abs yaw difference to the truth at its stamp. Count, mean, max |
| `odometry` | `/odom` aligned to the truth at its first sample in the run (rigid transform), then compared to the truth at each stamp: final and max position error, final yaw error, `drift_per_metre` = final position error / true distance since that sample |
| `tracking` | per `/tracked_obstacles` message: the `/ground_truth/dynamic_objects` sample nearest in time (≤ `truth_sync`). Greedy closest-first matching within `match_gate` (ties by truth id, then track id). `false_tracks` = unmatched tracks; `missed_tracks` = unmatched true objects within `tracking_range` of the true robot; `position_rmse_m` over matched pairs; both counts also per frame |
| `cpu_s` | live only: per stack node (`delivery_bot_bringup.stack`, found by executable path and `__node:=` in `/proc/<pid>/cmdline`), utime + stime during the run. `null` from a bag or without `/proc`; `{}` when no stack node runs on this machine |

### Output

`<output_dir>/run<index>_<start stamp ns>.json`, validated against [schema/run_metrics.schema.json](schema/run_metrics.schema.json)
(`schema_version` 1; also installed to `share/delivery_bot_evaluation/schema/`). It also holds:
- the outcome and the goal
- the parameters
- per-topic message counts in the run (`inputs`)
- `notes`

Floats are rounded to 6 decimals, and keys are sorted.

### Live and replay

The live node and `--bag` feed the same engine (`evaluator`):
- States go to the run segmenter in arrival order.
- Every other message is buffered.
- A closed run is evaluated once the stream (live: the node's clock, `/clock` in sim; bag: the newest
  `/ground_truth/odom` stamp, which follows the same clock) is `2 × margin` past its end. Samples that arrive up to one `margin` late still count.

A bag recorded next to the live recorder therefore gives the same report, apart from `source` and `cpu_s`
(`test_recorder.py` checks this). Record the topics above, with `/grid_step/state` and `/map` as transient-local
(`ros2 bag record --qos-profile-overrides-path`, or start the recording before the goal).

### Parameters

| Parameter | Default | |
| --- | --- | --- |
| `output_dir` | `~/.ros/evaluation` | where the JSON files go (live; `--output-dir` for bags) |
| `run_timeout_s` | 900 | s, a run without an end state closes as `timeout`; 0 = never |
| `step_size` | 0.5 | m, the executive's step |
| `goal_tolerance` | 0.25 | m, the executive's default; for `success` |
| `footprint_length`, `footprint_width`, `footprint_center_x` | 0.66, 0.54, 0.245 | m, the URDF `base_link` collision box |
| `match_gate` | 1.0 | m |
| `tracking_range` | 8.0 | m |
| `truth_sync` | 0.06 | s |
| `interpolation_gap` | 0.1 | s |
| `collision_merge` | 0.5 | s |
| `clearance_search` | 3.0 | m |
| `margin` | 0.5 | s, the evaluation window around a run and the reorder delay |
| `occupied_threshold` | 65 | `/map` cells at or above this are obstacles |

### Limits

- The success criterion uses `goal_tolerance`, not the tolerance of a goal sent with its own value: the state
  message doesn't carry it.
- Static clearance needs a published `/map` (map server, core#12).
- `planning_time` includes the action round trip and the executive's own processing.
