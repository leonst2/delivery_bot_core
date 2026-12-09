// Command gating of the safety supervisor (delivery_bot_core#20, #61): forwards the controller's commands
// (/drive_cmd_raw) to the drive (/drive_cmd), clamped to the robot limits, and stops the robot once when the commands
// stop arriving. ROS-free, so it is unit tested without a node. The scan-based stop and slow-down zones are not part
// of it yet (#20).

#ifndef DELIVERY_BOT_SAFETY_COMMAND_GATE_HPP_
#define DELIVERY_BOT_SAFETY_COMMAND_GATE_HPP_

#include <cstdint>
#include <optional>

namespace delivery_bot_safety
{

struct Command
{
  double speed{0.0};           // m/s, + forward
  double steering_angle{0.0};  // rad, + left
};

struct GateParams
{
  double max_forward_speed{2.0};          // m/s
  double max_reverse_speed{0.6};          // m/s (magnitude)
  double max_steering{0.373500};          // rad (21.4 deg)
  std::int64_t watchdog_ns{200'000'000};  // no command for this long -> stop

  /// Throws std::invalid_argument for non-positive or non-finite limits.
  void validate() const;
};

class CommandGate
{
public:
  /// Throws std::invalid_argument for invalid parameters.
  explicit CommandGate(GateParams params = {});

  /// A controller command received at `now_ns` (steady clock): the command to forward, clamped to the limits
  /// (non-finite values become 0).
  Command forward(const Command & command, std::int64_t now_ns);

  /// Watchdog, called periodically: a stop command (speed 0, steering held) once, when the last forwarded command was
  /// moving and nothing has arrived for watchdog_ns. Otherwise nothing, so other command sources aren't overridden.
  std::optional<Command> check(std::int64_t now_ns);

  /// True after a watchdog stop, until the next command.
  [[nodiscard]] bool stopped_by_watchdog() const { return stopped_by_watchdog_; }

private:
  GateParams params_;
  std::optional<std::int64_t> last_ns_;
  Command last_;
  bool stopped_by_watchdog_{false};
};

}  // namespace delivery_bot_safety

#endif  // DELIVERY_BOT_SAFETY_COMMAND_GATE_HPP_
