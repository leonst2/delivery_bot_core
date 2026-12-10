# delivery_bot_safety

Safety supervisor: the last line of defence between the step controller and the motors. It stops the robot from the
scan, latches the stop until it is released, slows down near obstacles, clamps commands and runs a command watchdog.

| | |
| --- | --- |
| Card | [delivery_bot_core#20](https://github.com/leonst2/delivery_bot_core/issues/20) (forwarding: [#61](https://github.com/leonst2/delivery_bot_core/issues/61)) |
| Language | C++ (rclcpp) |
| Executable | `safety` |

## Topics and services

| | Type | Direction | Notes |
| --- | --- | --- | --- |
| `/drive_cmd_raw` | `delivery_bot_interfaces/AckermannCommand` | in | from the step controller (#19) |
| `/scan/filtered` | `sensor_msgs/LaserScan` | in | sensor-data QoS; `inf`/`nan` beams are ignored |
| `/odom` | `nav_msgs/Odometry` | in | `twist.linear.x`, the measured speed |
| `/tf_static` | `tf2_msgs/TFMessage` | in | `base_link → lidar_link`; until it arrives, `lidar_fallback_*` (the URDF mount) |
| `/drive_cmd` | `delivery_bot_interfaces/AckermannCommand` | out | to Unity or the robot's drive |
| `/safety/release` | service `std_srvs/Trigger` | server | clears a latched stop; refused while an obstacle is within `margin` straight ahead or behind |
| `/safety/state` | `std_msgs/String` (transient-local) | out | `STATE: detail` on every change, e.g. `STOPPED_LATCHED: obstacle 0.18 m along the motion (stop zone 0.64 m)` |
| `/heartbeat` | `delivery_bot_interfaces/Heartbeat` | out | OK while forwarding or slowing; WARN while latched, without a scan, or after a watchdog stop |

The node subscribes only to sensors, odometry and `/drive_cmd_raw`. It doesn't depend on the planner or the executive,
so a crash there can't leave the robot driving.

## Behaviour

**Zones.** The motion is the commanded steering (curvature tan(δ)/`wheelbase`) and speed v = max(|commanded|,
|measured|), signed by the command (or by the odometry when the command is 0). The footprint (the planner's, padded by
`sample_step`/2) is swept along that arc every `sample_step`, forwards or backwards. The first scan point it touches is
the hit at arc length s.

- **Stop zone:** s ≤ d_stop(v) = v · `reaction_time` + v² / (2 · `decel`) + `margin`.
- **Slow-down zone:** a further `slow_length` beyond it. The commanded speed is scaled by (s − d_stop) / `slow_length`,
  from 1 at the far end to 0 at the stop zone.
- Steering always passes through, so the robot can still steer while held.

**States** (`/safety/state`):

| State | When | Output |
| --- | --- | --- |
| `FORWARDING` | nothing in the zones | the clamped command |
| `SLOWING` | a hit in the slow-down zone | the speed scaled down |
| `STOPPED_LATCHED` | a stop-zone hit while the robot moves (\|odom\| > `moving_speed`) | speed 0 until `/safety/release` |
| `BLOCKED` | a stop-zone hit at rest | speed 0, not latched: the command is held until the zone is clear |
| `NO_SCAN` | no scan for `scan_timeout` | speed 0, not latched |
| `WATCHDOG_STOP` | no `/drive_cmd_raw` for `watchdog_timeout` after a moving command | one stop command |

- **Latency.** Every scan is evaluated against the last command and odometry. When it gives a stop and the last
  published command was moving, the stop is published from the scan callback at once, not on the next controller
  command (median < 20 ms in the node test).
- **Release.** The executive calls `/safety/release` when it accepts a new goal. The goal that was running when the
  latch fired has already ended as `ERROR_BLOCKED` (see [delivery_bot_executive](../delivery_bot_executive/README.md)).
  A release is refused while an obstacle is within `margin` straight ahead or behind.
- **Clamping.** Speed is clamped to [−`max_reverse_speed`, `max_forward_speed`] and steering to ±`max_steering`.
  Non-finite values become 0.
- **Watchdog.** There's no continuous command stream, so other command sources such as the keyboard in free driving
  aren't overridden. The step controller publishes only while a step runs and ends each step with its own stop, so the
  watchdog only fires when the controller dies mid-step.

## Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `reaction_time` | `0.15` | s, scan period plus processing |
| `decel` | `3.0` | m/s², braking (the sim drive's ramp-down) |
| `margin` | `0.10` | m, always kept clear; also the release check |
| `slow_length` | `1.5` | m beyond the stop zone |
| `sample_step` | `0.05` | m between swept footprint samples |
| `wheelbase` | `0.49` | m |
| `footprint.x_min`, `x_max`, `y_min`, `y_max`, `padding` | the planner's | m, same names as `/planner` |
| `moving_speed` | `0.05` | m/s; above it a stop-zone hit latches |
| `scan_timeout` | `0.5` | s without a scan before `NO_SCAN` |
| `max_forward_speed`, `max_reverse_speed` | `2.0`, `0.6` | m/s |
| `max_steering` | `0.3735` | rad (21.4°) |
| `watchdog_timeout` | `0.2` | s without a command before the stop |
| `watchdog_check_period` | `0.02` | s, steady clock |
| `lidar_fallback_x`, `_y`, `_yaw` | `0.455`, `0`, `0` | lidar pose in `base_link` until `/tf_static` has it |
| `base_frame` | `base_link` | |
| `heartbeat_period` | `0.25` | s |

## Tests

`colcon test --packages-select delivery_bot_safety`:

- `test_zones.cpp`: stop distance; stop and slow zones straight, on an arc and in reverse; points beside the sweep; no
  motion; invalid parameters; a timing check (a 360-beam scan in < 1 ms, asserted outside CI).
- `test_safety_state.cpp`: forwarding, no scan, slowing, latch until release, refused release, blocked at rest,
  watchdog, clamping.
- `test_command_gate.cpp`: clamping and the watchdog (#61).
- `test_node.py`: the node alone with fake `/drive_cmd_raw`, `/scan/filtered` and `/odom` (no planner or executive):
  scan-to-stop latency (median < 20 ms), latch, release and refused release.

## Limitations

- The scan is 2D: obstacles below or above the lidar plane are the costmap's job (stereo).
- The sweep uses the current command's curvature, not the planned path.
