// The safety supervisor's decisions (delivery_bot_core#20), ROS-free: what goes to /drive_cmd for every controller
// command, scan and watchdog tick.
//
//   FORWARDING       commands pass (clamped to the robot limits)
//   SLOWING          an obstacle in the slow-down zone: speed scaled down
//   BLOCKED          at rest, the command would drive into the stop zone: speed 0, not latched
//   STOPPED_LATCHED  an obstacle in the stop zone while moving (collision imminent): speed 0 until release()
//   WATCHDOG_STOP    the commands stopped arriving: one stop
//   NO_SCAN          no scan for scan_timeout: speed 0, nothing can be checked
//
// Steering always passes (held at its last value while stopped). Stops are published once, never as a stream, so
// other command sources are not overridden.

#ifndef DELIVERY_BOT_SAFETY_SAFETY_STATE_HPP_
#define DELIVERY_BOT_SAFETY_SAFETY_STATE_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "delivery_bot_safety/command_gate.hpp"
#include "delivery_bot_safety/zones.hpp"

namespace delivery_bot_safety
{

enum class State : std::uint8_t {
  kForwarding,
  kSlowing,
  kBlocked,
  kStoppedLatched,
  kWatchdogStop,
  kNoScan,
};

/// FORWARDING, SLOWING, ...
const char * to_string(State state);

struct SafetyParams
{
  GateParams gate;
  double moving_speed{0.05};                  // m/s, |odom speed| above this counts as moving (a stop zone hit latches)
  std::int64_t scan_timeout_ns{500'000'000};  // no scan for this long -> NO_SCAN
};

class SafetyState
{
public:
  SafetyState(SafetyZones zones, SafetyParams params);

  /// A controller command (/drive_cmd_raw): the command for /drive_cmd.
  Command command(const Command & raw, std::int64_t now_ns);
  /// A scan as points in base_link: a stop to publish right away, if the robot must stop now.
  std::optional<Command> scan(std::vector<Eigen::Vector2d> points, std::int64_t now_ns);
  /// Measured forward speed (/odom twist.linear.x).
  void odom(double speed) { odom_speed_ = speed; }
  /// Periodic check: the watchdog stop, or the stop when the scans stopped while moving.
  std::optional<Command> tick(std::int64_t now_ns);
  /// Clears a latched stop unless an obstacle is still within the stop margin; `reason` says why not.
  bool release(std::string & reason);

  [[nodiscard]] State state() const { return state_; }
  /// Human-readable detail of the current state, e.g. "obstacle 0.18 m ahead (stop zone 0.40 m)".
  [[nodiscard]] const std::string & detail() const { return detail_; }
  [[nodiscard]] bool latched() const { return state_ == State::kStoppedLatched; }

private:
  [[nodiscard]] Motion motion(const Command & command) const;
  [[nodiscard]] bool moving() const;
  [[nodiscard]] bool scan_fresh(std::int64_t now_ns) const;
  void set(State state, std::string detail);
  Command published(Command command);
  /// The zone decision for `command`; may latch. Returns the speed factor (0 = stop).
  double decide(const Command & command, std::int64_t now_ns);

  SafetyZones zones_;
  SafetyParams params_;
  CommandGate gate_;
  State state_{State::kForwarding};
  std::string detail_;
  std::vector<Eigen::Vector2d> points_;
  std::optional<std::int64_t> scan_ns_;
  double odom_speed_{0.0};
  Command last_raw_;  // last clamped controller command
  Command last_out_;  // last command sent to the drive
};

}  // namespace delivery_bot_safety

#endif  // DELIVERY_BOT_SAFETY_SAFETY_STATE_HPP_
