# delivery_bot_safety

Safety supervisor: emergency stop from the scan, command watchdog and gating.

| | |
| --- | --- |
| Card | [delivery_bot_core#20](https://github.com/leonst2/delivery_bot_core/issues/20) |
| Language | C++ (rclcpp) |
| Executable | `safety` |

**Status: partial ([#61](https://github.com/leonst2/delivery_bot_core/issues/61)).** `safety` forwards the controller's
commands to the drive, clamped to the robot limits, and stops the robot when they stop arriving. The scan-based stop
and slow-down zones and the latched collision stop with `/safety/release` are still open in #20.

## Topics

| Topic | Type | Direction | Notes |
| --- | --- | --- | --- |
| `/drive_cmd_raw` | `delivery_bot_interfaces/AckermannCommand` | in | from the step controller (#19) |
| `/drive_cmd` | `delivery_bot_interfaces/AckermannCommand` | out | to Unity or the robot's drive |
| `/safety/state` | `std_msgs/String` (transient-local) | out | `FORWARDING` or `WATCHDOG_STOP`, plus a note that the zones aren't active yet |
| `/heartbeat` | `delivery_bot_interfaces/Heartbeat` | out | OK |

## Behaviour

- Every `/drive_cmd_raw` is forwarded with speed clamped to [−`max_reverse_speed`, `max_forward_speed`] and steering to
  ±`max_steering`. Non-finite values become 0.
- **Watchdog:** if the last forwarded command was moving and no `/drive_cmd_raw` arrives for `watchdog_timeout`, the node
  publishes one stop command (speed 0, steering held). There's no continuous stream, so other command sources such as
  the keyboard in free driving aren't overridden. The step controller publishes only while a step runs and ends each
  step with its own stop, so the watchdog only fires when the controller dies mid-step.

## Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `max_forward_speed`, `max_reverse_speed` | `2.0`, `0.6` | m/s |
| `max_steering` | `0.3735` | rad (21.4°) |
| `watchdog_timeout` | `0.2` | s without a command before the stop |
| `watchdog_check_period` | `0.02` | s, steady clock |
| `heartbeat_period` | `0.25` | s |
