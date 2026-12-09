// Safety supervisor (delivery_bot_core#20): the last line between the controller and the motors.
//
// Implemented so far (#61): /drive_cmd_raw is forwarded to /drive_cmd, clamped to the robot limits, and a watchdog
// stops the robot once when the commands stop arriving. Not yet: the scan-based stop and slow-down zones and the
// latched collision stop with /safety/release (#20).

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include <delivery_bot_interfaces/msg/ackermann_command.hpp>
#include <delivery_bot_interfaces/msg/heartbeat.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "delivery_bot_safety/command_gate.hpp"

namespace delivery_bot_safety
{

using delivery_bot_interfaces::msg::AckermannCommand;
using delivery_bot_interfaces::msg::Heartbeat;

namespace
{

constexpr const char * kNoZones = "obstacle zones not active yet (#20)";

std::int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
    .count();
}

}  // namespace

class SafetyNode : public rclcpp::Node
{
public:
  SafetyNode()
  : Node("safety"),
    gate_(read_params())
  {
    const double heartbeat_period = declare_parameter("heartbeat_period", 0.25);
    const double watchdog_check_period = declare_parameter("watchdog_check_period", 0.02);

    command_pub_ = create_publisher<AckermannCommand>("/drive_cmd", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("/safety/state", rclcpp::QoS(1).transient_local().reliable());
    heartbeat_pub_ = create_publisher<Heartbeat>("/heartbeat", 10);
    raw_sub_ = create_subscription<AckermannCommand>(
      "/drive_cmd_raw", 10, [this](const AckermannCommand & command) { on_command(command); });
    // Wall timers run on the steady clock: with use_sim_time, ROS timers stop without /clock.
    watchdog_timer_ =
      create_wall_timer(std::chrono::duration<double>(watchdog_check_period), [this] { check_watchdog(); });
    heartbeat_timer_ =
      create_wall_timer(std::chrono::duration<double>(heartbeat_period), [this] { publish_heartbeat(); });
    publish_state("FORWARDING");
  }

private:
  GateParams read_params()
  {
    GateParams p;
    p.max_forward_speed = declare_parameter("max_forward_speed", p.max_forward_speed);
    p.max_reverse_speed = declare_parameter("max_reverse_speed", p.max_reverse_speed);
    p.max_steering = declare_parameter("max_steering", p.max_steering);
    watchdog_timeout_ = declare_parameter("watchdog_timeout", 0.2);
    p.watchdog_ns = static_cast<std::int64_t>(watchdog_timeout_ * 1e9);
    return p;
  }

  void on_command(const AckermannCommand & raw)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    const bool was_stopped = gate_.stopped_by_watchdog();
    const Command out = gate_.forward({raw.speed, raw.steering_angle}, steady_ns());
    AckermannCommand command = raw;
    command.speed = static_cast<float>(out.speed);
    command.steering_angle = static_cast<float>(out.steering_angle);
    command_pub_->publish(command);
    if (was_stopped) {
      publish_state("FORWARDING");
    }
  }

  void check_watchdog()  // NOLINT(readability-function-cognitive-complexity): log macros
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto stop = gate_.check(steady_ns());
    if (!stop) {
      return;
    }
    AckermannCommand command;
    command.header.stamp = now();
    command.header.frame_id = "base_link";
    command.speed = static_cast<float>(stop->speed);
    command.steering_angle = static_cast<float>(stop->steering_angle);
    command_pub_->publish(command);
    publish_state("WATCHDOG_STOP");
    RCLCPP_WARN(get_logger(), "no /drive_cmd_raw for %.0f ms: stopped", watchdog_timeout_ * 1e3);
  }

  void publish_state(const std::string & state)
  {
    std_msgs::msg::String message;
    message.data = state + " (" + kNoZones + ")";
    state_pub_->publish(message);
  }

  void publish_heartbeat()
  {
    Heartbeat message;
    message.header.stamp = now();
    message.node = get_name();
    message.status = Heartbeat::OK;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      message.detail = std::string(gate_.stopped_by_watchdog() ? "watchdog stop, " : "forwarding, ") + kNoZones;
    }
    heartbeat_pub_->publish(message);
  }

  double watchdog_timeout_{0.2};  // s, set by read_params()
  std::mutex mutex_;
  CommandGate gate_;
  rclcpp::Publisher<AckermannCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<Heartbeat>::SharedPtr heartbeat_pub_;
  rclcpp::Subscription<AckermannCommand>::SharedPtr raw_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

}  // namespace delivery_bot_safety

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<delivery_bot_safety::SafetyNode>());
  rclcpp::shutdown();
  return 0;
}
