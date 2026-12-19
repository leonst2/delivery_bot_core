# delivery_bot_step_controller

Step controller (`ExecuteStep` action): drives exactly one grid step along the planned path and stops, unless the
next step replaces it on the way (continuous driving, #68).

| | |
| --- | --- |
| Card | [delivery_bot_core#19](https://github.com/leonst2/delivery_bot_core/issues/19) |
| Language | Rust (rclrs) |
| Executables | `step_controller` (the node), `step_demo` (test client for the simulation) |
| Library | `delivery_bot_step_controller` (no ROS): reference path, speed profile, steering law, step state machine, bicycle model |

## Interface

| | |
| --- | --- |
| Action | `/execute_step` (`delivery_bot_interfaces/ExecuteStep`) |
| In | the goal's `path` (`nav_msgs/Path`, one direction, no cusp), `/tf` + `/tf_static` (`path.header.frame_id → base_link`), `/odom` |
| Out | `/drive_cmd_raw` (`AckermannCommand`) at the control rate, only while a step runs (incl. its stop phase); `/heartbeat` |

The safety supervisor (#20) forwards `/drive_cmd_raw` to `/drive_cmd`.

A goal drives min(`step_size`, path length) along `path` at up to `max_speed` (0 = `default_speed`, capped at
2.0 m/s forward and 0.6 m/s in reverse). The executive (#21) passes the piece from
`delivery_bot_planner.steps.segment()`, so the path is exactly one step, but a longer path works too. A new goal
pre-empts the running one, which ends as `ERROR_CANCELLED`.

| Result | When |
| --- | --- |
| `success`, `ERROR_NONE` | Progress along the path within `distance_tolerance` (0.05 m) of the step length, and \|v\| < 0.02 m/s |
| `ERROR_INVALID_PATH` | < 2 poses, NaN, a cusp, yaws that don't fit the motion, no `frame_id`, `step_size` ≤ 0 |
| `ERROR_TRACKING_LOST` | Cross-track error > 0.3 m, or the pose or `/odom` older than 0.2 s |
| `ERROR_TIMEOUT` | Longer than `timeout_factor` × nominal duration + `timeout_extra` |
| `ERROR_CANCELLED` | Cancel request or pre-emption (a replacing goal) |

Every step ends with zero speed commands until the robot stands still (at most `stop_timeout`), whatever the
outcome, unless a new goal replaces it first. A replacing goal that arrives while the robot drives forward (or
backward, in the new step's direction) faster than `stopped_speed` starts its drive phase at that speed, without
pre-steering: the replaced step's last drive command, or the measured speed if it was braking already. The robot
then doesn't stop between steps (#68); the executive sends such a goal as the rest of the running step plus the
next one. `distance_travelled` (result and feedback) is the odometry distance driven in the step, and
`final_cross_track_error` is signed (+ = left of the path). `ERROR_SAFETY_STOP` is not produced yet (#20).

## How it works

1. **Reference.** The goal's poses become a `delivery_bot_geometry::Path` again: each interval is one
   constant-curvature segment (curvature = Δyaw / arc length, from the chord and Δyaw). On the planner's 5 cm arcs
   that rebuilds the arcs exactly, and the crate's exact closest point and tracking errors work on it.
2. **Pre-steer.** Speed 0 until the steering command has reached its start value (from the last step's command,
   at most 7 rad/s), so the first centimetres aren't driven with the wrong steering. Skipped when a replacing goal
   continues a moving robot.
3. **Drive.** Every cycle: progress and errors from the closest point; steering from the law below, clamped to
   ±21.4° (atan(wheelbase / R_min)) and slew-limited to 7 rad/s; speed from a trapezoidal profile:
   min(max, previous + a·dt, max(sqrt(2·d·remaining), creep)).
4. **Stop.** At the end of the step (`remaining ≤ stop_lead`) the speed command is 0 until |v| < 0.02 m/s. If the
   robot has stopped short by more than the tolerance, it creeps on.

**Steering law** (rear axle, e_y cross-track + left, e_θ heading error, κ_r the path's steering curvature a little
ahead of the closest point):

  κ = κ_r·cos e_θ / (1 − κ_r·e_y) − k_y·e_y·sin(e_θ)/e_θ − k_θ·sign(v)·e_θ,  δ = atan(L·κ)

The first term is the exact feed-forward on arcs. The feedback makes V = e_y² + e_θ²/k_y non-increasing for either
sign of v, so the same law drives forward and in reverse, and it doesn't depend on the speed's magnitude (good for
0.5 m steps that are mostly acceleration and braking). Pure pursuit was not used: on a 0.5 m step its lookahead runs
past the end of the step.

The pose is taken at the newest `base_link` transform (not at the node clock's "now"), and the control loop runs
on the node clock, so in the simulation it follows `/clock` and pauses with it. Same inputs give the same commands.

## Parameters

| Parameter | Default | |
| --- | --- | --- |
| `wheelbase`, `min_turning_radius` | 0.49 m, 1.25 m | steering limit 21.4° |
| `max_steering_rate` | 7.0 rad/s | servo slew rate |
| `max_speed_forward`, `max_speed_reverse` | 2.0, 0.6 m/s | |
| `default_speed` | 0.5 m/s | when the goal's `max_speed` is 0 |
| `max_accel`, `max_decel` | 0.5, 0.5 m/s² | |
| `k_heading`, `k_cross_track` | 3.0 1/m, 4.0 1/m² | |
| `curvature_preview` | 0.05 m | feed-forward curvature taken this far ahead (steering lag) |
| `creep_speed`, `stop_lead` | 0.05 m/s, 0 m | end of the step; `stop_lead` compensates a stopping lag |
| `distance_tolerance`, `stopped_speed` | 0.05 m, 0.02 m/s | when a step is done |
| `presteer_tolerance` | 0.01 rad | |
| `max_cross_track_error` | 0.3 m | abort |
| `stale_timeout`, `input_loss_timeout` | 0.2 s, 0.5 s | a pose or odometry older than `stale_timeout` is missing; shorter gaps than `input_loss_timeout` brake along `max_decel` and drive on, longer ones abort (tracking lost) |
| `timeout_factor`, `timeout_extra`, `stop_timeout` | 2.0, 2.0 s, 2.0 s | |
| `control_rate` | 50 Hz | node clock |
| `base_frame` | `base_link` | |

## Tests

`cargo test` (CI's Rust step) runs the unit tests (reference, profile, steering, parameters) and
`tests/closed_loop.rs`, which drives the controller against a kinematic bicycle model (steering rate limit, 0.1 s
speed lag) step after step like the executive: 10 steps on straights, R = 2 m arcs left and right, reverse straight
and arc, and an S-curve. It checks cross-track RMS < 0.05 m, every step's progress and odometry distance within
0.05 m of 0.5 m, a zero command at the end of each step, and |δ| ≤ 21.4° and |Δδ| ≤ 7 rad/s × dt on every
cycle. It also covers starting 0.1 m / 5° off the path, pre-steering, a short path, stopping short and creeping on,
pushes off the path, a blocked robot (timeout), cancel and lost inputs, short input gaps that only brake, and bit-identical commands on two runs.
Continuous driving: steps replaced 0.3 m before their end keep the speed at ≥ 80 % of the cruise speed over a straight,
an arc and a straight, a replacement while braking drives on without stopping, and only a moving robot skips
pre-steering.

## In the simulation

Localization (#8) and the safety supervisor (#20) are still stubs, so for a check in Unity, drive in the `odom`
frame and forward the commands yourself (`/drive_cmd_raw` → `/drive_cmd`). `step_demo` sends one step after
another along a straight line or an arc from the robot's current pose and prints the cross-track RMS and the step
length errors:

```bash
ros2 run delivery_bot_step_controller step_demo --shape left --radius 2.0 --steps 10 --ros-args -p use_sim_time:=true
```

Options: `--shape straight|left|right`, `--radius`, `--steps`, `--step-size`, `--speed`, `--reverse`, `--frame`.

## Limitations

- The controller doesn't know the zone layer. The executive checks each step's footprint against `/map/zones` before
  it sends the goal, with a margin for the tracking error (delivery_bot_core#66).

- The 0.05 m step-length tolerance relies on the robot stopping within a few centimetres of a zero command. With a
  slower drive response, raise `stop_lead`.
- `ERROR_SAFETY_STOP` needs `/safety/state` from #20.
