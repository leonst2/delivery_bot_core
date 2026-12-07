// description_publisher (delivery_bot_core#5): the robot's URDF -> /robot_description, its fixed joints -> /tf_static
// and its moving joints, driven by /joint_states -> /tf. Replaces robot_state_publisher, which the stack must not use.
#pragma once

#include <cstddef>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <delivery_bot_interfaces/msg/heartbeat.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "delivery_bot_description_publisher/urdf_model.hpp"

namespace delivery_bot_description_publisher
{

class DescriptionPublisherNode : public rclcpp::Node
{
public:
  explicit DescriptionPublisherNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // Loads and parses the URDF; on failure sets error_ and returns false.
  bool load(const std::string & path);
  void publish_description(const std::string & xml);
  void publish_static();
  void on_joint_states(const sensor_msgs::msg::JointState & msg);
  void publish_heartbeat();

  Model model_;
  std::vector<std::size_t> moving_;             // indices into model_.joints, in URDF order
  std::map<std::string, std::size_t> by_name_;  // moving joint name -> index into model_.joints
  std::string error_;                           // non-empty: no TF is published

  // Heartbeat bookkeeping.
  std::optional<rclcpp::Time> last_joint_states_;  // steady clock
  std::set<std::string> seen_;                     // moving joints that had a position
  std::set<std::string> unknown_;                  // names in /joint_states that aren't moving URDF joints
  std::set<std::string> outside_limits_;           // joints whose last position was outside the limits
  std::size_t tf_count_{0};

  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr description_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
  rclcpp::Publisher<delivery_bot_interfaces::msg::Heartbeat>::SharedPtr heartbeat_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

}  // namespace delivery_bot_description_publisher
