# delivery_bot_bringup

Starts the whole stack with one command, the same way on the simulation and the robot, and monitors every node.

```bash
ros2 launch delivery_bot_bringup stack.launch.py sim:=true|false map:=<path or name>
```

| Argument | Default | Meaning |
| --- | --- | --- |
| `sim` | `false` | Adds the `params/sim.yaml` overlay |
| `map` | empty | Static map, passed to the nodes as `map_path`: a path, or the name of a map the map server ships (`city`, `augsburg`) |
| `localization` | `mcl` | `mcl` or `ground_truth` (simulation runs only) |
| `perception`, `mapping`, `planning`, `executive` | `true` | Set to `false` to skip that stage for partial runs; `mapping:=full` also enables global occupancy mapping |
| `viz` | `false` | Starts the `viz` node and the planner/step-controller debug markers (`/viz/*`, see [delivery_bot_viz](../delivery_bot_viz/README.md)). Off on the robot to save bandwidth |

## Nodes

`delivery_bot_bringup/stack.py` lists every node with its stage, package, executable and respawn policy. Each
component has its own package; the executive stage runs `executive` and `mission_manager`, both from
`delivery_bot_executive`, and neither is restarted after a crash (a new process doesn't know the running goal or
mission). Until its card lands, that package's executable is a stub that only publishes heartbeats. The
card replaces the stub and keeps the row, unless it renames the executable.

Stages start in dependency order: description → odometry → localization → perception → mapping → planning →
executive. A stage starts once every node of the previous stage has sent a heartbeat. If that takes more than 30 s,
the launch shuts down.

## Parameters

`params/common.yaml` is shared by sim and robot. `params/sim.yaml` may only hold simulation differences, which
`test/test_params.py` enforces.

`common.yaml` sets the zone codes the robot may drive on (`zones.allowed`, delivery_bot_core#65) for the costmap
(`/map/zones`) and the planner (`/map/zones/coarse`); `test_params.py` checks that both lists are equal.

| Topic | Publisher | Subscribers |
| --- | --- | --- |
| `/map` | map_server | costmap, localization, tracker, evaluation |
| `/map/coarse` | map_server (chunked maps) | planner |
| `/map/zones` | map_server (chunked maps with `layers: [zones]`) | costmap |
| `/map/zones/coarse` | map_server (chunked maps with `layers: [zones]`) | planner |

## Health

- Every stack node publishes `delivery_bot_interfaces/Heartbeat` on `/heartbeat` at >= 2 Hz. Python nodes use
  `HeartbeatPublisher` from `heartbeat.py`.
- `health_monitor` publishes `/health` (latched `diagnostic_msgs/DiagnosticArray`, one status per node, sorted by
  name). A node without a heartbeat for 1 s gets level `STALE` and the message `stalled`.
- `ros2 run delivery_bot_bringup health_check --timeout 30` exits 0 once every node is OK.

Heartbeats and the monitor run on the **steady clock**, not on ROS time. With `use_sim_time`, ROS timers stop without
`/clock`, so healthy nodes would look stalled until Unity enters Play mode, and again whenever it pauses.

Stop the launch with SIGINT. On SIGTERM, `ros2 launch` exits without stopping its nodes.
