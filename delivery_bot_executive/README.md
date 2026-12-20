# delivery_bot_executive

Grid-step executive (`NavigateToGoal`): halt → perceive → update map → plan → yield check → move one step, until the
goal is reached. With `continuous` (default) the next step is prepared and joined while one drives, so the robot only
halts when no step is ready (#68). The mission manager (#22) runs multi-stop missions on top of it, see
[Mission manager](#mission-manager).

| | |
| --- | --- |
| Card | [delivery_bot_core#21](https://github.com/leonst2/delivery_bot_core/issues/21), [delivery_bot_core#66](https://github.com/leonst2/delivery_bot_core/issues/66) (zone checks), [delivery_bot_core#22](https://github.com/leonst2/delivery_bot_core/issues/22) (mission manager) |
| Language | Python (rclpy) |
| Executables | `executive`, `mission_manager` |
| Modules | `loop` (the state machine, no ROS), `yield_check` and `zones` (geometry, no ROS), `planar_tf` (latest-transform tree), `executive` (the node), `mission` (missions and the `MissionRunner`, no ROS), `mission_manager` (the node) |

## Interface

| | Type | |
| --- | --- | --- |
| `/navigate_to_goal` | action `delivery_bot_interfaces/NavigateToGoal` (server) | Goal in `map` (or an empty frame). `goal_tolerance` 0 = the parameter. Feedback: the state and `distance_remaining`. |
| `/goal_pose` | `geometry_msgs/PoseStamped` (in) | Same as a goal without a result (minimap click, sim#18). |
| `/grid_step/state` | `delivery_bot_interfaces/GridStepState` (out, transient-local) | Every transition, with `step_index` (steps done), `replans`, `yields`, `goal` and `detail`. A replan's reason is in the `detail` of the state after it (`replanned: blocked 2.3 m ahead`). |
| `/plan_path` | action `PlanPath` (client) | From the current pose (empty `start.frame_id`) to the goal, every cycle. |
| `/execute_step` | action `ExecuteStep` (client) | The next `step_size` of the plan, or (continuous) a goal that replaces the running step: the rest of it plus the next step. |
| `/costmap/update` | service `std_srvs/Trigger` (client) | Returns once both costmaps include every observation received before the call (#14). |
| `/safety/release` | service `std_srvs/Trigger` (client) | Called once per accepted goal to clear a latched safety stop (#20). Skipped if the service isn't there; a refusal is logged. |
| `/safety/state` | `std_msgs/String` (in, transient-local) | `STOPPED_LATCHED: …` fails the running goal (see below). |
| `/odom` | `nav_msgs/Odometry` (in) | `twist.linear.x` for the halt check, by the message stamps. |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` (in) | `map → … → base_link` for the goal check. |
| `/scan/filtered`, `/stereo/points`, `/tracked_obstacles` | `LaserScan`, `PointCloud2`, `TrackedObstacleArray` (in) | PERCEIVE waits for one of each that is newer than the halt (`perceive_topics`). |
| `/map/zones`, `/map/zones/coarse` | `nav_msgs/OccupancyGrid` (in, transient-local) | The zone layer (delivery_bot_core#65): zone codes in the map server's window and over the whole area, for the zone checks (see below). Width 0: no zones. Not subscribed with `zones.enabled: false`; an empty `zones_topic` / `coarse_zones_topic` leaves one out. |
| `/heartbeat` | `delivery_bot_interfaces/Heartbeat` (out) | OK with the state; WARN while an input has been missing for > `input_warn_after` or a server isn't there. |

## The loop

| State | Leaves when | Next |
| --- | --- | --- |
| HALT | `/odom` has been below `halt_speed` for `halt_duration` and the pose is known | DONE if within the goal tolerance, else PERCEIVE |
| PERCEIVE | every topic in `perceive_topics` has a message stamped after the robot stopped and newer than the one used last time | UPDATE_MAP (or PLAN without `update_costmap`) |
| UPDATE_MAP | `/costmap/update` responded | PLAN; on failure HALT, FAILED (`ERROR_INTERNAL`) after `max_replan_failures` in a row |
| PLAN | `PlanPath` finished | zone check, then yield check; on failure HALT and perceive again, FAILED (`ERROR_NO_PATH`) after `max_replan_failures` in a row; a step rejected by the zone check: HALT, FAILED (`ERROR_NO_PATH`) after `max_replan_failures` in a row |
| YIELD | a tracked obstacle would cross the next step | PERCEIVE (the robot stays halted); FAILED (`ERROR_BLOCKED`) after yielding for `yield_timeout` |
| MOVE_ONE_STEP | `ExecuteStep` finished | HALT; a failed step (or one without progress, see below) counts, FAILED (`ERROR_BLOCKED`) after `max_step_failures` in a row |
| DONE, FAILED | a new goal | HALT (FAILED at once for a goal in a forbidden zone with no allowed zone nearby) |

- **Continuous driving (#68).** With `continuous`, the loop prepares the next step while MOVE_ONE_STEP drives, with
  the same checks: every perceived topic with a message stamped after the step started (or was joined), a costmap
  update, a plan from the robot's current pose, and the yield check (horizon from standstill, so conservative). The
  next step is then joined by `delivery_bot_planner.steps.continuation_poses`: it starts on the fresh plan where the
  running step ends, and the `ExecuteStep` goal runs from the robot to its end and replaces the running goal. The step
  controller continues at the current speed, and the replaced goal's result isn't reported. The state stays
  MOVE_ONE_STEP (detail `step n joined`), and `step_index` counts joined steps. There's no join when the plan leaves the step's end by more than `continuation_offset` (or 0.5 rad), when
  it reverses there (cusp) or ends there (the goal), when a track would cross it, when a lookahead plan or costmap
  update fails (not counted as failures), or when a new goal, a cancel or a safety stop is pending. The running step
  then brakes to its end and the loop goes on through HALT as below. When a step ends while its lookahead still
  waits, a running plan is cancelled and a costmap update's late answer is skipped.
- **Replans:** every cycle (and every lookahead) asks the planner, but the planner keeps the goal's route unless
  something calls for a search (delivery_bot_core#67). `replans` counts the searches after the goal's first plan,
  failed ones included, and not the plans that kept the route (`PlanPath` result `reused`). A search's
  `replan_reason` is logged and shown in the next state's `detail`.
- **The step** is `delivery_bot_planner.steps.segment_poses(path, 0, step_size)`. Every plan starts at the robot, so
  the step is the first `step_size` of it, shorter at the end of a direction run and never across a cusp.
- **The yield check** only runs when `/tracked_obstacles` is perceived. It's conservative: each track's disc
  sweeps a capsule from `position` to `position + velocity × T` (T = the nominal step duration from `max_speed`,
  `accel` and `decel`, plus `yield_time_margin`), grown by `yield_padding`. That capsule is tested against the padded
  footprint at every pose of the step. A track that has been slower than `stationary_speed` for `stationary_timeout`
  is ignored. Static obstacles are the costmap's job, and the next PLAN goes around them.
- **No progress.** A step that "succeeds" but travelled less than min(`min_step_progress`, half its length) counts
  as failed. Otherwise a plan that keeps starting with a run shorter than the step controller's tolerance would loop
  forever: the step succeeds at once, the pose doesn't change, and the next plan is the same (#43).
- **A new goal or a cancel** first cancels a running `PlanPath` or `ExecuteStep` and waits for its result, so the
  step controller has stopped the robot. A running `/costmap/update` can't be cancelled, so it's awaited. The old
  goal then ends as `ERROR_CANCELLED`, and the new one starts at HALT. A cancel ends in IDLE.
- **Safety stop (#20).** When `/safety/state` turns `STOPPED_LATCHED`, a collision was imminent and the supervisor
  has stopped the robot. The running plan or step is cancelled and the goal ends FAILED (`ERROR_BLOCKED`, message
  `safety stop: <reason>`), so the mission ends rather than retrying into the obstacle. The next goal releases the
  latch through `/safety/release` and starts at HALT. A new goal that is already pending wins over the stop.
- **Zones (delivery_bot_core#66).** The costmap and the planner make the zones outside `zones.allowed` lethal (#65),
  so planned paths keep to sidewalks and crosswalks. The executive checks the result against the zone layer itself
  (`zones.py`), with the same `zones.allowed`; code 0 (no data) is never forbidden:
  - **Step check.** Before a step is sent (and before a step is joined), the robot's footprint is swept along the
    step on `/map/zones`. The step controller follows the planned arcs closely (cross-track RMS < 0.05 m, its Rust
    model isn't reachable from Python), so the predicted arc is the step's own poses with a margin for the tracking
    error: the unpadded footprint grown by `zones.step_margin`, sampled so that no footprint point moves more than
    5 cm between samples and grown by another 2.5 cm, so the swept area is covered (as `delivery_bot_collision`'s
    swept check). If the footprint already touches forbidden cells at the step's start, the forbidden cells under it
    grown by `zones.escape_band` are exempt, so a robot that stands on a forbidden cell (or lies a few cm over a
    border after a step along it) can leave it; the planner's start escape exempts the same cells. If the footprint touches any other forbidden cell, the step isn't driven: the state
    goes back to HALT (`step leaves the allowed zones (n/N): zone 2 at (x, y), s m into the step`), the next plan
    counts as a replan with reason `step leaves the allowed zones` (also when the planner keeps its route), and the
    goal fails with `ERROR_NO_PATH` after `max_replan_failures` rejected steps in a row. A step that passes resets
    the count. A joined step that fails the check isn't joined (not counted): the running step stops at its end and
    the check runs again after the halt. The check lives here rather than in the step controller because the
    executive owns the replan and failure counting and already has the step's poses; the step controller has no map.
    With the planner's padding (0.05 m) and its swept check (another 2.5 cm), paths it plans on an up-to-date costmap
    pass; the check catches what reaches the robot past the costmap: a costmap still waiting for matching zones, a
    kept route checked on an older costmap, a step leaving a pose next to a zone edge, a joined step.
  - **Goal snapping.** A goal (`/navigate_to_goal` or `/goal_pose`) whose footprint at the goal's heading (the
    planner's padded footprint, or the step check's if that is larger) touches a forbidden cell, on a street or in the
    water or just at the edge of a sidewalk, is moved to the nearest cell centre whose code is allowed and where that
    footprint fits, within `zones.goal_snap_radius`. The heading stays. The search uses `/map/zones` if the window
    contains the goal, else `/map/zones/coarse`. Nearest is by cell offset from the goal's cell (exact integers),
    ties by row offset, then column offset, both ascending. The move is logged and shown in the next state's detail
    (`goal moved from (x, y) (zone 2) to (x, y), d m (fine zones)`), and `/grid_step/state` carries the moved goal.
    Without an allowed cell in reach the goal fails at once with `ERROR_NO_PATH` (`goal (x, y) in zone 9: no
    allowed cell where the robot fits within 5.0 m`). A goal in a no-data cell, or outside both grids, is kept: the
    planner decides. The coarse zones were downsampled with "allowed wins", so a goal checked on them is checked again, from the
    requested pose, before the first plan after the window contains it.
  - Without a zone layer (a single map, `layers: []`, or `zones.enabled: false`) nothing changes.
- **Determinism.** The state machine takes all times from stamps and the node clock, and checks tracks in id order.
  The same events give the same transitions and steps (`test_loop.py::test_deterministic`). A replay test against a
  recording waits for the record/replay harness (#27).
- **Sim reset.** When the node clock jumps back, the transforms and every remembered stamp are cleared.

## Parameters

| Parameter | Default | |
| --- | --- | --- |
| `step_size` | 0.5 m | |
| `goal_tolerance` | 0.25 m | position only, when the goal's is 0 |
| `max_replan_failures`, `max_step_failures` | 3, 3 | in a row |
| `min_step_progress` | 0.02 m | a step must travel min(this, half its length) |
| `halt_speed`, `halt_duration` | 0.02 m/s, 0.2 s | |
| `perceive_topics` | `/scan/filtered`, `/stereo/points`, `/tracked_obstacles` | `[]` waits for nothing |
| `update_costmap` | true | |
| `plan_time_limit` | 1.0 s | `PlanPath.time_limit` |
| `max_speed` | 0.5 m/s | `ExecuteStep.max_speed` (0 = the controller's default) and the step duration estimate |
| `accel`, `decel` | 0.5, 0.5 m/s² | step duration estimate (as the step controller) |
| `stationary_speed`, `stationary_timeout` | 0.1 m/s, 2.0 s | |
| `yield_timeout`, `yield_padding`, `yield_time_margin` | 30 s, 0.2 m, 1.0 s | |
| `footprint.{x_min,x_max,y_min,y_max,padding}` | −0.085, 0.575, −0.27, 0.27, 0.05 m | as the planner |
| `continuous` | true | join the next step while one drives (#68); false halts after every step |
| `continuation_offset` | 0.3 m | max distance between the fresh plan and the running step's end for a join |
| `zones.enabled` | true | the zone checks; false: `/map/zones*` aren't subscribed |
| `zones.allowed` | `[3, 4, 6, 10]` | zone codes the robot may drive on; `common.yaml` keeps it equal to the costmap's and the planner's (`test_params.py`) |
| `zones.goal_snap_radius` | 5.0 m | how far a goal in a forbidden zone may move |
| `zones.step_margin` | 0.025 m | tracking error allowance around the unpadded footprint in the step check (plus 2.5 cm for the sampling) |
| `zones.escape_band` | 0.1 m | a step from a pose on forbidden cells may touch the forbidden cells this close around it; keep it equal to the planner's `start_escape.band` |
| `zones_topic`, `coarse_zones_topic` | `/map/zones`, `/map/zones/coarse` | empty: not subscribed |
| `map_frame`, `base_frame` | `map`, `base_link` | |
| `input_warn_after`, `tick_rate` | 2.0 s, 20 Hz | |

## Until the inputs exist

The scan filter (#9), stereo (#10) and costmap (#14) are still stubs, and so are odometry and localization
(#7, #8). Turn off what isn't published yet, otherwise the loop waits in PERCEIVE (heartbeat WARN):

```bash
ros2 run delivery_bot_executive executive --ros-args -p use_sim_time:=true \
  -p perceive_topics:='[]' -p update_costmap:=false
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 3.0}}}"
```

`/odom` and `map → base_link` are always needed.

## Tests

`colcon test --packages-select delivery_bot_executive`:

- `test_loop.py`: every transition with scripted events, without ROS. Covers:
  - the halt condition, the goal check, perceive stamps and disabled inputs
  - costmap, plan and step failures with their limits
  - yielding, stationary tracks and the yield timeout
  - pre-emption and cancel in every phase
  - the safety stop
  - a clock reset, and determinism
  - the zone checks: a rejected step replans and fails after the limit, the count resets, a joined step isn't
    joined, goals moved, rejected, kept in no-data, checked again on the window, determinism
- `test_yield_check.py`, `test_planar_tf.py`: the geometry and the transform tree.
- `test_zones.py`: the footprint's cells (strict overlap, rotated), the sampling, the step check (an arc cutting onto
  the street, margins, the start exemption, no data, crosswalk and water, the first cell), and snapping (kept,
  moved to where the footprint fits, ties, rejected, no data, coarse outside the window).
- `test_mission.py`: the mission parser (every rejection) and the `MissionRunner` without ROS: order and dwell,
  retry/skip/abort, a pre-empted goal (cancels whatever the policy), cancel, return to start, a clock reset during a
  dwell, the example missions, payloads that would crash the parsers, determinism.
- `test_mission_manager_node.py`: the mission manager in-process against a fake `NavigateToGoal` server and TF: the
  latched idle state, an inline mission with a dwell and return to start, a mission file and mission ids, start while
  running and cancel (the goal is cancelled), retry then abort, a goal pre-empted by `/goal_pose` (the mission ends
  cancelled), rejected starts, crashing payloads (rejected, the node keeps serving), a mission file that isn't UTF-8.
- `test_executive_node.py`: the node in-process against fake `PlanPath`/`ExecuteStep` servers, `/costmap/update`,
  TF, odometry and sensors. Covers a full run, `/goal_pose`, pre-emption and cancel (the step is cancelled before the
  next HALT), a safety latch (`ERROR_BLOCKED`), one `/safety/release` per goal, rejected goals, and the zone layer
  (a goal moved off the street and driven to, one in the water rejected, `zones.enabled: false`).

## Mission manager

`mission_manager` (delivery_bot_core#22) turns single goals into missions: a list of steps run in order through
`/navigate_to_goal`. The node translates; the state machine is `mission.MissionRunner` (no ROS, all times passed in).

| | Type | |
| --- | --- | --- |
| `/mission/start` | service `delivery_bot_interfaces/StartMission` | `name`: loads `<missions_dir>/<name>.yaml`; `mission_json`: an inline mission with the same structure, wins when non-empty. Response `accepted`, `message`, `mission_id` (`<name>-<n>`, n counts the node's accepted starts from 1). Refused while a mission runs (`mission <id> running, cancel first`) and for an invalid mission (the message says what and where). |
| `/mission/cancel` | service `std_srvs/Trigger` | Cancels the running `NavigateToGoal` goal (the executive halts the robot), ends every open step `cancelled` and the mission `cancelled`. `success: false` (`no mission running`) without a mission. |
| `/mission/state` | `std_msgs/String` (out, transient-local) | JSON, on every change; an `idle` document at startup. See below. |
| `/navigate_to_goal` | action `NavigateToGoal` (client) | One goal per goto step, frame `map`, with the mission's `goal_tolerance`. |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` (in) | `map → base_link` when a mission starts, the pose of `return_to_start`. |
| `/heartbeat` | `Heartbeat` (out) | OK with the state; WARN while a goal waits for the `/navigate_to_goal` server. |

### Missions

YAML files in `missions_dir` (the installed `share/delivery_bot_executive/missions` by default) or a JSON string, same
structure:

```yaml
name: augsburg_centre          # default: the file name ("mission" for mission_json)
frame: map                     # must be map (the default)
goal_tolerance: 0.25           # m, > 0, optional: default the goal_tolerance parameter
on_failure: {policy: retry, retries: 2}   # abort (default), skip or retry
steps:
  - {type: goto, x: 39.5, y: -124.5, yaw: -1.73, label: Goal_Centre}   # yaw (rad) optional, default 0
  - {type: wait, seconds: 10.0, label: hand over}                       # > 0, sim time
  - {type: return_to_start}                                             # the pose when the mission started
```

Validation is strict: unknown fields, unknown step types, numbers that aren't numbers (booleans included) or aren't
finite (integers too large for a float included), goto `x`/`y` beyond ±10⁶ m, `seconds <= 0`, `goal_tolerance <= 0`,
empty `steps`, a non-integer or negative `retries` and any other frame reject the start, and so do documents the
parser can't take (nested too deeply, integers with too many digits, a mission file that isn't UTF-8). A mission name
may only hold letters, digits, `_` and `-`. A mission with `return_to_start` is rejected while `map → base_link` is
unknown. `label` defaults to `(x, y)`, `wait <s> s` and `start`. Any other error while handling `/mission/start` or
`/mission/cancel` is logged and answered with `internal error: …`, so a bad request can't stop the node (it isn't
respawned).

**Failure policy.** A goto step fails when its goal isn't reached: rejected, or aborted (`ERROR_NO_PATH`,
`ERROR_BLOCKED`, …). A pre-empted goal is not a failure, see below. `abort` fails the mission; `skip` marks the step `skipped` and goes
on, and the mission ends `partial`; `retry` sends the same goal again up to `retries` more times (default 1), then
aborts. Steps that were not run end `cancelled` (`not run`).

**`/goal_pose` during a mission.** The executive treats a `/goal_pose` (a minimap click) like a new goal: it
pre-empts the mission's action goal, which ends aborted with `ERROR_CANCELLED` (`pre-empted by a new goal`;
aborted, not cancelled, because nobody cancelled it through the action). The operator's goal wins: whatever the
policy, a result with `ERROR_CANCELLED` ends the mission `cancelled` with the message `pre-empted by another goal
(/goal_pose)`, no retry and no skip, and the robot drives to the clicked goal. The manager's own cancels end the
mission before their result arrives, so every `ERROR_CANCELLED` it sees comes from someone else (a `/goal_pose`, or
another `NavigateToGoal` client's goal or cancel).

### State

```json
{"mission_id": "augsburg_centre-1", "name": "augsburg_centre", "state": "running", "current": 0, "message": "started",
 "steps": [{"type": "goto", "label": "Goal_Centre", "status": "active", "attempts": 1, "message": "", "steps": 0,
            "replans": 0, "yields": 0, "start_time": 12.5, "end_time": null,
            "goal": {"x": 39.5, "y": -124.5, "yaw": -1.7261}}]}
```

- `state`: `idle` (no mission yet), `running`, `succeeded`, `partial` (finished with skipped steps), `failed`,
  `cancelled`. `current`: the running step's index, -1 when no mission runs.
- Step `status`: `pending`, `active`, `succeeded`, `failed`, `skipped`, `cancelled`. `attempts`: goals sent (1 for a
  wait). `steps`, `replans`, `yields`: from the `NavigateToGoal` results, summed over the attempts. `message`: the
  last result (`ERROR_NO_PATH: …`, `retry 1 of 2: …`). `start_time`, `end_time`: sim seconds, `null` until set.
  `goal`: the pose sent (goto, return_to_start), `null` for a wait.
- A dwell runs on the node clock (sim time). If the clock jumps back during a dwell (sim reset), the dwell starts over.

### Parameters

| Parameter | Default | |
| --- | --- | --- |
| `missions_dir` | `share/delivery_bot_executive/missions` | where `/mission/start` finds `<name>.yaml` |
| `goal_tolerance` | 0.25 m | the executive's default, for missions without `goal_tolerance` |
| `map_frame`, `base_frame` | `map`, `base_link` | |
| `tick_rate` | 10 Hz | dwell checks and goals waiting for the server (ROS time) |

### Example missions

For the sim's Augsburg city (delivery_bot_sim CitySim, map `augsburg`), at its named points (`City/Waypoints`,
delivery_bot_sim#14) converted to the map frame (x = Unity z, y = −Unity x, yaw = −Unity yaw):

| Mission | Start the robot at | Steps | On failure |
| --- | --- | --- | --- |
| `augsburg_centre` | Spawn_Centre (−105.5, 54.5) | Goal_Centre, wait 10 s, back | retry 2 |
| `augsburg_west` | Spawn_West (−212.5, 101.5) | Goal_West, wait 5 s, Spawn_Centre, wait 5 s, back | skip |

```bash
ros2 service call /mission/start delivery_bot_interfaces/srv/StartMission "{name: augsburg_centre}"
ros2 topic echo /mission/state   # matches the latched QoS on its own; --qos-durability alone would not
ros2 service call /mission/cancel std_srvs/srv/Trigger
```

## Limitations

- The mission manager has no step timeout or watchdog: if `/navigate_to_goal` dies during a goal, no result arrives
  and the mission stays `running` until `/mission/cancel`. (The executive isn't respawned, so the stack's health check
  shows it.)
- `return_to_start` uses the latest `map → base_link` when the mission starts, without an age check, and reuses its
  yaw. Start the mission only once the localization is current (after a sim reset, wait for the new pose).

- The step check predicts the driven arc as the planned step plus a margin; it doesn't simulate the step
  controller. A robot that strays further than `zones.step_margin` + 2.5 cm (the controller aborts at 0.3 m
  cross-track) can still touch a forbidden zone.
- Goal snapping ignores reachability: the nearest allowed cell may be behind a wall. The planner then fails the goal
  as for any unreachable goal.

- The goal check is position only. The planner already ends the path at the goal's heading.
- The yield check uses each track's current velocity over the whole step (no turning prediction). It's
  conservative, so in dense traffic the robot waits rather than squeezes.
