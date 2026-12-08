#include "delivery_bot_safety/command_gate.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace delivery_bot_safety
{

namespace
{

double finite_or_zero(double value) { return std::isfinite(value) ? value : 0.0; }

}  // namespace

void GateParams::validate() const
{
  const bool ok = max_forward_speed > 0.0 && std::isfinite(max_forward_speed) && max_reverse_speed > 0.0 &&
                  std::isfinite(max_reverse_speed) && max_steering > 0.0 && std::isfinite(max_steering) &&
                  watchdog_ns > 0;
  if (!ok) {
    throw std::invalid_argument("GateParams: limits and the watchdog period must be finite and > 0");
  }
}

CommandGate::CommandGate(GateParams params)
: params_(params)
{
  params_.validate();
}

Command CommandGate::forward(const Command & command, std::int64_t now_ns)
{
  last_.speed = std::clamp(finite_or_zero(command.speed), -params_.max_reverse_speed, params_.max_forward_speed);
  last_.steering_angle =
    std::clamp(finite_or_zero(command.steering_angle), -params_.max_steering, params_.max_steering);
  last_ns_ = now_ns;
  stopped_by_watchdog_ = false;
  return last_;
}

std::optional<Command> CommandGate::check(std::int64_t now_ns)
{
  if (!last_ns_ || last_.speed == 0.0 || now_ns - *last_ns_ < params_.watchdog_ns) {
    return std::nullopt;
  }
  last_.speed = 0.0;  // steering held
  stopped_by_watchdog_ = true;
  return last_;
}

}  // namespace delivery_bot_safety
