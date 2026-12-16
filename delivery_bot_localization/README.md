# delivery_bot_localization

Monte Carlo localization (particle filter) against the static map: estimates where base_link is in `map` from the
LiDAR scan and odometry, and publishes the correction as the TF `map → odom`. The planner, the executive and the
step controller build on it. The stack also starts the executable as `ground_truth_localization`, which passes the
simulation's ground truth through instead (for developing other cards without a working filter).

| | |
| --- | --- |
| Card | [delivery_bot_core#8](https://github.com/leonst2/delivery_bot_core/issues/8) |
| Language | Rust (rclrs) |
| Executable | `localization` |

The algorithms are a ROS-free library (`src/lib.rs`), so `cargo test` covers them without a running graph.
`src/runtime.rs` holds the node's input handling without ROS types, `src/main.rs` is the rclrs node around it. Keep
`build.rs`: every Rust node needs it (see the top-level README).

## Modes

`mode` is `mcl` or `ground_truth`. Empty (the default) picks it from the node name: `ground_truth_localization` →
`ground_truth`, anything else → `mcl`. The stack's `localization:=mcl|ground_truth` launch argument selects which
of the two nodes starts.

## Topics

| Topic | Type | Direction | Notes |
| --- | --- | --- | --- |
| `/map` | `nav_msgs/OccupancyGrid` (latched) | in | mcl. A new map rebuilds the likelihood field (about 0.7 s for the 2000 × 2000 city map) and keeps the particles. A chunked map's window (3000 × 3000, delivery_bot_core#73) is rebuilt whenever the robot crosses a chunk border: 0.24 s in a release build (`cargo test --release -- --ignored window_field_time`); scans wait meanwhile. The relocalization search only covers the window. |
| `scan_topic` (`/scan/filtered`) | `sensor_msgs/LaserScan` | in | mcl. Sensor-data QoS. |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | in | `odom → base_link` from odometry (#7); base_link → the scan's frame from `/tf_static` (description_publisher, #5); without it a scan is skipped and reported. |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` (`map`) | in | mcl. Restarts the filter around the pose, with the standard deviations from the covariance (at least 0.05 m / 0.02 rad). |
| `/grid_step/state` | `delivery_bot_interfaces/GridStepState` (latched) | in | mcl. Entering HALT requests one update with the next scan. |
| `/ground_truth/odom` | `nav_msgs/Odometry` | in | ground_truth only. Simulation, evaluation only. |
| `/tf` | `tf2_msgs/TFMessage` | out | `map → odom`. mcl: at every new odometry stamp, with the latest correction (so lookups never go stale while the filter waits for motion). ground_truth: per ground-truth sample. |
| `/pose` | `geometry_msgs/PoseWithCovarianceStamped` (`map`) | out | Per filter update, stamped with its scan. Covariance x, y, yaw; z, roll, pitch 1e6. |
| `/particles` | `geometry_msgs/PoseArray` (`map`) | out | mcl, per update. For RViz and debugging. |
| `/heartbeat` | `delivery_bot_interfaces/Heartbeat` | out | 4 Hz on the steady clock. |

## Model

1. **Likelihood field** (`src/field.rs`). An own exact Euclidean distance transform (Felzenszwalb and Huttenlocher,
   two 1D passes) gives every cell its distance to the nearest occupied cell (value ≥ 50). The distance is stored
   quantised to half cells in a u8 (4 MB for the city), and two lookup tables turn it into the log-likelihood of a
   beam ending there, `ln(z_hit · exp(−d² / 2σ²) + z_rand / max_range)`: a sharp one (`sigma_hit`) for the filter and
   a blurred one (`reloc_sigma`) for the coarse relocalization search. Unknown cells count as free.
2. **Prediction** (`src/motion.rs`). The odometry motion between two updates is split into rotation, translation,
   rotation (sample_motion_model_odometry, Probabilistic Robotics), with noise growing with each part (`alpha_*`).
   Reversing is a negative translation, not a half turn.
3. **Correction** (`src/sensor.rs`). Up to `beam_count` beams, spread evenly over the valid ones (finite, inside the
   scanner's range, not at range_max), are projected into the map through the scanner pose. A particle's weight is
   multiplied by the scan likelihood to the power `beam_gain` (tempering the independence assumption), in log space.
   A scan with fewer than `min_beams` valid beams isn't used: on an open square the scanner sees nothing within 12 m,
   and a handful of beams fits every pose alike.
4. **Resampling** (`src/filter.rs`). Low variance, when the effective sample size drops below half the particles, to
   a KLD-sampling count (`kld_*`, bins of `bin_size_xy` / `bin_size_yaw`) between `min_particles` and
   `max_particles`.
5. **Estimate.** The weighted mean of the heaviest histogram bin and its neighbours (circular mean for yaw), with
   their covariance. `map → odom` = estimate · (odom → base_link at the scan stamp)⁻¹.
6. **Update gate** (`src/gate.rs`). An update needs > `update_min_d` translation or > `update_min_a` rotation since
   the last one (odometry), or a HALT of the grid-step loop. While relocalizing or after a poor fit, every scan
   updates, also at standstill.
7. **Kidnapped robot.** The scan fit is the geometric mean beam likelihood of the mean particle weight (about 0.8 when
   tracking). The robot counts as lost when its short-term average (`alpha_fast`) falls below `lost_ratio` of the
   long-term one (`alpha_slow`), or when the fit stays below `lost_fit` for `lost_updates` updates. Then:
   - **Local search** for `reloc_local_updates` updates: candidate positions within `reloc_local_radius` of the last
     estimate, headings within `reloc_local_yaw` of its heading.
   - **Map-wide search** after that: candidate positions `reloc_step` apart with at least `min_clearance` from
     obstacles, a `1 / reloc_updates` share per update (shuffled), all `reloc_yaws` headings.

   Each search update scores its candidates with `reloc_beams` beams against the blurred field, refines the best
   `reloc_keep` on a small grid with all beams against the sharp field, and replaces `reloc_fraction` of the
   particles with them (sensor resetting, the targeted form of augmented MCL's random injection). Relocalization
   ends when one cluster holds `found_cluster_weight` of the weight and fits the scan with at least `found_fit`:
   after the local search alone, or else only after one full map-wide pass, so the true pose gets its chance against
   look-alike places.
8. **Inputs and clock** (`src/runtime.rs`). Scans wait until odometry has reached their stamp, so the lookup
   interpolates instead of extrapolating. Odometry stamps jumping back by more than a second (a restarted simulation)
   reset the gate; the particles stay, so a teleport shows up as a kidnapping.

Every random number comes from one seeded xoshiro256** generator (`seed`), and every loop runs in a fixed order:
the same seed and inputs give bit-identical estimates.

## Parameters

All are ROS parameters with these defaults (`src/params.rs`, `src/main.rs`). None differ between simulation and
robot yet.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `mode` | `""` | `mcl`, `ground_truth`, or empty: from the node name |
| `min_particles`, `max_particles` | 500, 5000 | KLD sampling bounds; `max_particles` after an initial pose and while relocalizing |
| `kld_error`, `kld_z` | 0.05, 2.33 | KLD bound and quantile (99 %) |
| `bin_size_xy`, `bin_size_yaw` | 0.25 m, 10° | histogram bins (KLD, estimate) |
| `alpha_rot_rot`, `alpha_rot_trans` | 0.05, 0.05 | rotation noise per rad and per m |
| `alpha_trans_trans`, `alpha_trans_rot` | 0.05, 0.02 | translation noise per m and per rad |
| `beam_count`, `min_beams` | 60, 20 | beams per update; scans with fewer valid beams aren't used |
| `max_range` | 12.0 | m |
| `sigma_hit`, `z_hit`, `z_rand` | 0.1 m, 0.9, 0.1 | beam model |
| `beam_gain` | 0.5 | exponent on the scan likelihood |
| `update_min_d`, `update_min_a` | 0.1 m, 5° | motion that triggers an update |
| `alpha_slow`, `alpha_fast` | 0.01, 0.3 | averaging rates of the scan fit |
| `lost_ratio`, `lost_fit`, `lost_updates` | 0.5, 0.4, 2 | lost detection |
| `found_fit`, `found_cluster_weight` | 0.5, 0.8 | end of the relocalization |
| `reloc_local_radius`, `reloc_local_yaw`, `reloc_local_updates` | 5 m, 30°, 3 | local search |
| `reloc_updates`, `reloc_step`, `reloc_yaws` | 5, 0.35 m, 24 | map-wide search: updates per pass, candidate spacing, headings |
| `reloc_beams`, `reloc_sigma`, `reloc_keep`, `reloc_fraction` | 12, 0.4 m, 50, 0.5 | search scoring and injection |
| `min_clearance` | 0.25 | m, candidates keep this distance from obstacles |
| `seed` | 0 | random numbers |
| `initial_x`, `initial_y`, `initial_yaw` | 0, 0, 0 | start pose before any `/initialpose` (m, rad) |
| `initial_std_xy`, `initial_std_yaw` | 0.25, 0.1 | spread around it (m, rad) |
| `scan_topic` | `/scan/filtered` | |
| `map_frame`, `odom_frame`, `base_frame` | `map`, `odom`, `base_link` | |
| `heartbeat_period` | 0.25 | s |

## Heartbeat

- **OK** while waiting for the map, scans or odometry (CI starts the stack without the simulation), and while
  tracking, with the update count, the fit and the particle count. Also OK when the last scan had too few beams
  ("odometry only").
- **WARN** while relocalizing, for 2 s after an update slower than 20 ms, and for 2 s after a problem (dropped scan,
  a scan skipped for a missing base_link → scan frame transform, clock reset, a rejected `/initialpose`).
- **ERROR** when scans arrive but no map has come 30 s after the first one.

## Tests

`cargo test` runs the unit tests of every module plus `src/scenarios.rs`, one test per acceptance criterion.
`src/synth.rs` (the card's mock) has a hand-built 30 m × 20 m yard with irregular boxes, the exported city map
(`delivery_bot_map_server/maps/city`), a ray caster with the sim LiDAR's layout (360 beams, 0.1–12 m, σ 0.02 m,
2 % dropouts), and a robot that wanders at 0.5 m/s with odometry noise (2 % speed, 3 % yaw rate).

| Criterion | Limit | Synthetic result |
| --- | --- | --- |
| Mean error while tracking, yard (150 updates) / city (200 updates) | < 0.15 m, < 2° | 0.03 m / 0.1°; 0.06 m / 0.1° |
| Convergence from 1 m / 10° off (3 cases, initial spread 1 m / 15°) | ≤ 5 updates | passes |
| Recovery after a kidnapping, yard (4 destinations) | ≤ 10 updates | 3–4 updates |
| Recovery after a kidnapping, city | ≤ 10 updates | up to a look-alike pose (see Limitations) |
| Start 2 m off on the city plaza (sees nothing), then driving to structure | ≤ 10 updates after the first usable scan | 3 updates |
| Same seed, same inputs | bit-identical | passes; another seed differs and still converges |
| Update time, default settings, city map (release, `cargo test --release -- --ignored update_time`) | < 20 ms | tracking median 0.16 ms; relocalization updates up to 15 ms (up to 28 ms with Unity running on the same machine) |

## In the simulation

`scripts/loc_eval.py` compares `/pose` with `/ground_truth/odom` until the metrics recorder (#23) exists. It reports
the tracking error, the share within 3σ and the updates until recovered after each teleport:

```bash
python3 delivery_bot_localization/scripts/loc_eval.py --duration 120 --ros-args -p use_sim_time:=true
```

Results in CitySim (default sensor noise; `/scan` relayed to `/scan/filtered` while the scan filter #9 is a stub;
scanner pose from the parameters while #5 is a stub):

| Situation | Result |
| --- | --- |
| Avenue at (0, 12) after `/initialpose` 0.5 m / 8° off | settled within one update at 0.03 m / 0.2°, fit 0.84 |
| Driving south along the avenue (grid steps), while odometry was sound | 0.015 m / 0.3° off; goal reached |
| Spawn plaza | 5 of 360 beams hit anything (four corner posts beyond 7 m): odometry only |
| Navigation runs with relocalization jumps | mean error up to 1.4 m: odometry drifted 18–62 % on those drives (see Limitations) |


## Limitations

- **The exported city repeats itself.** It is point-symmetric about the map centre, its blocks repeat along the
  avenues, and the spawn plaza is fourfold symmetric. A kidnapped robot can only be recovered up to a look-alike
  pose there: in the scenario test the filter settles on a pose 7.9 m along the street that scores the same as the
  truth on every scan. The local search (heading kept) avoids this whenever the robot was roughly where the filter
  thought, and the start pose or `/initialpose` must be roughly right. Distinct landmarks in the city would make
  global recovery possible.
- **Open squares.** With fewer than `min_beams` valid beams the filter only follows odometry. On the spawn plaza the
  scanner sees just the four corner posts beyond 7 m.
- **The scanner pose comes from parameters** until description_publisher (#5) publishes `/tf_static`.
- **Odometry drift in the simulation.** On some navigation drives `/odom` drifted by 18 to 62 % of the distance, while
  a straight forward/reverse test right after showed it within 2 %. The filter inherits such drift wherever the scan
  can't correct it (open squares, look-alike streets), and a lost filter then jumps, which makes the step controller
  abort and brake. Tracked in #47.
- **Tilted scans.** When the robot is tilted (about 4° once, after it got wedged at a post), the scan plane hits the
  ground about 7 m away; those beams aren't in the map and can outweigh the rest. Cleaning them is the scan filter's
  job (#9).
- **Relocalization updates are the slow ones.** A map-wide search update takes up to 15 ms on its own; under heavy
  load on the same machine it can exceed 20 ms (the heartbeat warns). Tracking updates take well under 1 ms.
