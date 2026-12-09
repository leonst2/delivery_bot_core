// Safety supervisor (delivery_bot_core#20): the last line between the controller and the motors.
//
// Forwards /drive_cmd_raw to /drive_cmd, clamped to the robot limits (#61), and gates it with the scan: an obstacle in
// the stop zone swept along the current motion stops the robot (latched until /safety/release while it was moving),
// one in the slow-down zone scales the speed down. A scan that puts an obstacle into the stop zone publishes the stop
// right away from the scan callback. A watchdog stops the robot once when the commands stop arriving; without scans
// nothing moves. It depends only on sensors, odometry and the controller's commands, so a crashed planner or executive
// can't leave the robot driving.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <delivery_bot_interfaces/msg/ackermann_command.hpp>
#include <delivery_bot_interfaces/msg/heartbeat.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "delivery_bot_collision/footprint.hpp"
#include "delivery_bot_safety/safety_state.hpp"
#include "delivery_bot_safety/zones.hpp"

namespace delivery_bot_safety
{

using delivery_bot_interfaces::msg::AckermannCommand;
using delivery_bot_interfaces::msg::Heartbeat;
using sensor_msgs::msg::LaserScan;

namespace
{

std::int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
    .count();
}

struct PlanarPose
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

std::string strip(const std::string & frame)
{
  return !frame.empty() && frame.front() == '/' ? frame.substr(1) : frame;
}

}  // namespace

class SafetyNode : public rclcpp::Node
{
public:
  SafetyNode()
  : Node("safety"),
    safety_(make_zones(), read_params())
  {
    const double heartbeat_period = declare_parameter("heartbeat_period", 0.25);
    const double watchdog_check_period = declare_parameter("watchdog_check_period", 0.02);
    lidar_.x = declare_parameter("lidar_fallback_x", 0.455);
    lidar_.y = declare_parameter("lidar_fallback_y", 0.0);
    lidar_.yaw = declare_parameter("lidar_fallback_yaw", 0.0);
    base_frame_ = declare_parameter("base_frame", std::string("base_link"));

    command_pub_ = create_publisher<AckermannCommand>("/drive_cmd", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("/safety/state", rclcpp::QoS(1).transient_local().reliable());
    heartbeat_pub_ = create_publisher<Heartbeat>("/heartbeat", 10);
    raw_sub_ = create_subscription<AckermannCommand>(
      "/drive_cmd_raw", 10, [this](const AckermannCommand & command) { on_command(command); });
    scan_sub_ = create_subscription<LaserScan>(
      "/scan/filtered", rclcpp::SensorDataQoS(), [this](const LaserScan & scan) { on_scan(scan); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("/odom", 10, [this](const nav_msgs::msg::Odometry & m) {
      const std::lock_guard<std::mutex> lock(mutex_);
      safety_.odom(m.twist.twist.linear.x);
    });
    tf_static_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(100).transient_local().reliable(),
      [this](const tf2_msgs::msg::TFMessage & m) { on_tf_static(m); });
    release_service_ = create_service<std_srvs::srv::Trigger>(
      "/safety/release",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request> &,
        const std::shared_ptr<std_srvs::srv::Trigger::Response> & response) { on_release(*response); });
    // Wall timers run on the steady clock: with use_sim_time, ROS timers stop without /clock.
    watchdog_timer_ = create_wall_timer(std::chrono::duration<double>(watchdog_check_period), [this] { on_tick(); });
    heartbeat_timer_ =
      create_wall_timer(std::chrono::duration<double>(heartbeat_period), [this] { publish_heartbeat(); });
    const std::lock_guard<std::mutex> lock(mutex_);
    publish_state_if_changed();
  }

private:
  SafetyZones make_zones()
  {
    delivery_bot_collision::FootprintParams f;
    f.x_min = declare_parameter("footprint.x_min", f.x_min);
    f.x_max = declare_parameter("footprint.x_max", f.x_max);
    f.y_min = declare_parameter("footprint.y_min", f.y_min);
    f.y_max = declare_parameter("footprint.y_max", f.y_max);
    f.padding = declare_parameter("footprint.padding", f.padding);
    ZoneParams z;
    z.reaction_time = declare_parameter("reaction_time", z.reaction_time);
    z.decel = declare_parameter("decel", z.decel);
    z.margin = declare_parameter("margin", z.margin);
    z.slow_length = declare_parameter("slow_length", z.slow_length);
    z.sample_step = declare_parameter("sample_step", z.sample_step);
    z.wheelbase = declare_parameter("wheelbase", z.wheelbase);
    return {f.make(), z};
  }

  SafetyParams read_params()
  {
    SafetyParams p;
    p.gate.max_forward_speed = declare_parameter("max_forward_speed", p.gate.max_forward_speed);
    p.gate.max_reverse_speed = declare_parameter("max_reverse_speed", p.gate.max_reverse_speed);
    p.gate.max_steering = declare_parameter("max_steering", p.gate.max_steering);
    p.gate.watchdog_ns = static_cast<std::int64_t>(declare_parameter("watchdog_timeout", 0.2) * 1e9);
    p.moving_speed = declare_parameter("moving_speed", p.moving_speed);
    p.scan_timeout_ns = static_cast<std::int64_t>(declare_parameter("scan_timeout", 0.5) * 1e9);
    return p;
  }

  void publish_command(const Command & out, const std_msgs::msg::Header & header)
  {
    AckermannCommand command;
    command.header = header;
    command.speed = static_cast<float>(out.speed);
    command.steering_angle = static_cast<float>(out.steering_angle);
    command_pub_->publish(command);
  }

  std_msgs::msg::Header stop_header()
  {
    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = base_frame_;
    return header;
  }

  void on_command(const AckermannCommand & raw)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    publish_command(safety_.command({raw.speed, raw.steering_angle}, steady_ns()), raw.header);
    publish_state_if_changed();
  }

  void on_scan(const LaserScan & scan)
  {
    const auto received = steady_ns();
    std::vector<Eigen::Vector2d> points;
    points.reserve(scan.ranges.size());
    const std::lock_guard<std::mutex> lock(mutex_);
    const double c = std::cos(lidar_.yaw);
    const double s = std::sin(lidar_.yaw);
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const double r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r >= scan.range_max) {
        continue;
      }
      const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const double lx = r * std::cos(a);
      const double ly = r * std::sin(a);
      points.emplace_back(lidar_.x + c * lx - s * ly, lidar_.y + s * lx + c * ly);
    }
    if (const auto stop = safety_.scan(std::move(points), received)) {
      publish_command(*stop, stop_header());
    }
    publish_state_if_changed();
  }

  void on_tf_static(const tf2_msgs::msg::TFMessage & message)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & t : message.transforms) {
      if (strip(t.header.frame_id) == base_frame_ && strip(t.child_frame_id) == "lidar_link") {
        const auto & q = t.transform.rotation;
        lidar_ = {
          t.transform.translation.x, t.transform.translation.y,
          std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
      }
    }
  }

  void on_tick()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (const auto stop = safety_.tick(steady_ns())) {
      publish_command(*stop, stop_header());
    }
    publish_state_if_changed();
  }

  void on_release(std_srvs::srv::Trigger::Response & response)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    std::string reason;
    response.success = safety_.release(reason);
    response.message = reason;
    publish_state_if_changed();
  }

  // NOLINTNEXTLINE(readability-function-cognitive-complexity): log macros
  void publish_state_if_changed()
  {
    std::string text = to_string(safety_.state());
    if (!safety_.detail().empty()) {
      text += ": " + safety_.detail();
    }
    if (text == last_state_) {
      return;
    }
    if (safety_.latched()) {
      RCLCPP_WARN(get_logger(), "%s", text.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "%s", text.c_str());
    }
    last_state_ = text;
    std_msgs::msg::String message;
    message.data = text;
    state_pub_->publish(message);
  }

  void publish_heartbeat()
  {
    Heartbeat message;
    message.header.stamp = now();
    message.node = get_name();
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      const State state = safety_.state();
      const bool warn = state == State::kStoppedLatched || state == State::kNoScan || state == State::kWatchdogStop;
      message.status = warn ? Heartbeat::WARN : Heartbeat::OK;
      message.detail = last_state_;
    }
    heartbeat_pub_->publish(message);
  }

  std::mutex mutex_;
  SafetyState safety_;
  PlanarPose lidar_;
  std::string base_frame_;
  std::string last_state_;
  rclcpp::Publisher<AckermannCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<Heartbeat>::SharedPtr heartbeat_pub_;
  rclcpp::Subscription<AckermannCommand>::SharedPtr raw_sub_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr release_service_;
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
