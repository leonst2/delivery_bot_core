#include "delivery_bot_safety/safety_state.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace delivery_bot_safety
{

namespace
{

std::string metres(const char * format, double a, double b)
{
  std::array<char, 96> text{};
  std::snprintf(text.data(), text.size(), format, a, b);
  return text.data();
}

}  // namespace

const char * to_string(State state)
{
  switch (state) {
    case State::kForwarding:
      return "FORWARDING";
    case State::kSlowing:
      return "SLOWING";
    case State::kBlocked:
      return "BLOCKED";
    case State::kStoppedLatched:
      return "STOPPED_LATCHED";
    case State::kWatchdogStop:
      return "WATCHDOG_STOP";
    case State::kNoScan:
      return "NO_SCAN";
  }
  return "UNKNOWN";
}

SafetyState::SafetyState(SafetyZones zones, SafetyParams params)
: zones_(std::move(zones)),
  params_(params),
  gate_(params.gate)
{
}

Motion SafetyState::motion(const Command & command) const
{
  Motion m;
  const double magnitude = std::max(std::abs(command.speed), std::abs(odom_speed_));
  const double sign = command.speed != 0.0 ? command.speed : odom_speed_;
  m.speed = 0.0;
  if (sign != 0.0) {
    m.speed = sign < 0.0 ? -magnitude : magnitude;
  }
  m.curvature = zones_.curvature(command.steering_angle);
  return m;
}

bool SafetyState::moving() const { return std::abs(odom_speed_) > params_.moving_speed; }

bool SafetyState::scan_fresh(std::int64_t now_ns) const
{
  return scan_ns_.has_value() && now_ns - *scan_ns_ <= params_.scan_timeout_ns;
}

void SafetyState::set(State state, std::string detail)
{
  state_ = state;
  detail_ = std::move(detail);
}

Command SafetyState::published(Command command)
{
  last_out_ = command;
  return command;
}

double SafetyState::decide(const Command & command, std::int64_t now_ns)
{
  if (latched()) {
    return 0.0;
  }
  if (!scan_fresh(now_ns)) {
    if (command.speed != 0.0 || last_out_.speed != 0.0) {
      set(State::kNoScan, "no /scan/filtered: obstacles can't be checked");
      return 0.0;
    }
    return 1.0;
  }
  const ZoneResult zone = zones_.evaluate(points_, motion(command));
  switch (zone.zone) {
    case Zone::kStop:
      if (moving()) {
        set(
          State::kStoppedLatched,
          metres("obstacle %.2f m along the motion (stop zone %.2f m)", zone.hit, zone.stop_distance));
      } else {
        set(
          State::kBlocked,
          metres("obstacle %.2f m along the command (stop zone %.2f m)", zone.hit, zone.stop_distance));
      }
      return 0.0;
    case Zone::kSlow:
      set(State::kSlowing, metres("obstacle %.2f m ahead: speed x %.2f", zone.hit, zone.scale));
      return zone.scale;
    case Zone::kClear:
      break;
  }
  if (state_ != State::kWatchdogStop || command.speed != 0.0) {
    set(State::kForwarding, "");
  }
  return 1.0;
}

Command SafetyState::command(const Command & raw, std::int64_t now_ns)
{
  last_raw_ = gate_.forward(raw, now_ns);
  Command out = last_raw_;
  out.speed *= decide(last_raw_, now_ns);
  return published(out);
}

std::optional<Command> SafetyState::scan(std::vector<Eigen::Vector2d> points, std::int64_t now_ns)
{
  points_ = std::move(points);
  scan_ns_ = now_ns;
  if (latched()) {
    return std::nullopt;
  }
  // Re-check the motion the robot is executing now: a cyclist may have stepped into it since the last command.
  const double factor = decide(last_raw_, now_ns);
  if (factor == 0.0 && (last_out_.speed != 0.0 || moving())) {
    return published({0.0, last_out_.steering_angle});
  }
  return std::nullopt;
}

std::optional<Command> SafetyState::tick(std::int64_t now_ns)
{
  if (gate_.check(now_ns)) {
    last_raw_.speed = 0.0;
    if (!latched()) {
      set(State::kWatchdogStop, "no /drive_cmd_raw: stopped");
    }
    if (last_out_.speed != 0.0) {
      return published({0.0, last_out_.steering_angle});
    }
    return std::nullopt;
  }
  if (!scan_fresh(now_ns) && last_out_.speed != 0.0) {
    if (!latched()) {
      set(State::kNoScan, "no /scan/filtered: obstacles can't be checked");
    }
    return published({0.0, last_out_.steering_angle});
  }
  return std::nullopt;
}

bool SafetyState::release(std::string & reason)
{
  if (!latched()) {
    reason = "not latched";
    return true;
  }
  const double margin = zones_.params().margin;
  for (const double direction : {1.0, -1.0}) {
    const double hit = zones_.first_hit(points_, {direction, 0.0}, margin);
    if (std::isfinite(hit)) {
      reason = std::string("obstacle within the stop margin ") + (direction > 0.0 ? "ahead" : "behind");
      return false;
    }
  }
  set(State::kForwarding, "released");
  reason = "released";
  return true;
}

}  // namespace delivery_bot_safety
