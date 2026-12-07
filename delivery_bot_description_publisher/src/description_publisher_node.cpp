#include "delivery_bot_description_publisher/description_publisher_node.hpp"

#include <chrono>
#include <cstddef>
#include <exception>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <utility>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "delivery_bot_description_publisher/kinematics.hpp"

namespace delivery_bot_description_publisher
{

namespace
{

using delivery_bot_interfaces::msg::Heartbeat;
using sensor_msgs::msg::JointState;
using std_msgs::msg::String;
using tf2_msgs::msg::TFMessage;

geometry_msgs::msg::TransformStamped to_msg(const Joint & joint, const Eigen::Isometry3d & transform)
{
  const TranslationQuaternion tq = decompose(transform);
  geometry_msgs::msg::TransformStamped msg;
  msg.header.frame_id = joint.parent;
  msg.child_frame_id = joint.child;
  msg.transform.translation.x = tq.translation.x();
  msg.transform.translation.y = tq.translation.y();
  msg.transform.translation.z = tq.translation.z();
  msg.transform.rotation.x = tq.rotation.x();
  msg.transform.rotation.y = tq.rotation.y();
  msg.transform.rotation.z = tq.rotation.z();
  msg.transform.rotation.w = tq.rotation.w();
  return msg;
}

std::string join(const std::set<std::string> & names)
{
  std::string out;
  for (const std::string & name : names) {
    out += (out.empty() ? "" : ", ") + name;
  }
  return out;
}

}  // namespace

DescriptionPublisherNode::DescriptionPublisherNode(const rclcpp::NodeOptions & options)
: Node("description_publisher", options)
{
  const std::string urdf_path = declare_parameter("urdf_path", std::string());
  const double heartbeat_period = declare_parameter("heartbeat_period", 0.25);

  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  description_pub_ = create_publisher<String>("/robot_description", latched);
  tf_static_pub_ = create_publisher<TFMessage>("/tf_static", latched);
  tf_pub_ = create_publisher<TFMessage>("/tf", rclcpp::QoS(100));
  heartbeat_pub_ = create_publisher<Heartbeat>("/heartbeat", 10);

  if (load(urdf_path)) {
    publish_static();
    joint_states_sub_ = create_subscription<JointState>(
      "/joint_states", rclcpp::QoS(50), [this](const JointState & msg) { on_joint_states(msg); });
  }

  // A wall timer runs on the steady clock. With use_sim_time, ROS timers stop without /clock.
  heartbeat_timer_ =
    create_wall_timer(std::chrono::duration<double>(heartbeat_period), [this] { publish_heartbeat(); });
}

bool DescriptionPublisherNode::load(const std::string & path_parameter)
{
  std::string path = path_parameter;
  if (path.empty()) {
    try {
      path = ament_index_cpp::get_package_share_directory("delivery_bot") + "/urdf/delivery_bot.urdf";
    } catch (const std::exception & e) {
      error_ = std::string("package delivery_bot not found: ") + e.what();
      RCLCPP_ERROR(get_logger(), "%s", error_.c_str());
      return false;
    }
  }
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    error_ = "can't read " + path;
    RCLCPP_ERROR(get_logger(), "%s", error_.c_str());
    return false;
  }
  const std::string xml((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());

  ParseResult result = parse_urdf(xml);
  for (const std::string & warning : result.warnings) {
    RCLCPP_WARN(get_logger(), "%s: %s", path.c_str(), warning.c_str());
  }
  if (!result.ok()) {
    for (const std::string & error : result.errors) {
      RCLCPP_ERROR(get_logger(), "%s: %s", path.c_str(), error.c_str());
    }
    error_ = path + ": " + result.errors.front();
    return false;
  }
  model_ = std::move(result.model);
  for (std::size_t i = 0; i < model_.joints.size(); ++i) {
    if (model_.joints[i].moving()) {
      moving_.push_back(i);
      by_name_.emplace(model_.joints[i].name, i);
    }
  }
  publish_description(xml);
  RCLCPP_INFO(
    get_logger(), "%s: robot '%s', root %s, %zu fixed and %zu moving joints", path.c_str(), model_.name.c_str(),
    model_.root.c_str(), model_.joints.size() - moving_.size(), moving_.size());
  return true;
}

void DescriptionPublisherNode::publish_description(const std::string & xml)
{
  String msg;
  msg.data = xml;
  description_pub_->publish(msg);
}

void DescriptionPublisherNode::publish_static()
{
  TFMessage msg;
  const rclcpp::Time stamp = now();
  for (const Joint & joint : model_.joints) {
    if (joint.moving()) {
      continue;
    }
    auto transform = to_msg(joint, joint_transform(joint));
    transform.header.stamp = stamp;
    msg.transforms.push_back(transform);
  }
  tf_static_pub_->publish(msg);
}

void DescriptionPublisherNode::on_joint_states(const JointState & msg)
{
  last_joint_states_ = steady_clock_.now();
  // The positions by name. Without a position array as long as the names, the message carries no positions.
  std::map<std::string, double> positions;
  const bool has_positions = msg.position.size() == msg.name.size();
  for (std::size_t i = 0; i < msg.name.size(); ++i) {
    if (by_name_.count(msg.name[i]) == 0) {
      unknown_.insert(msg.name[i]);
      continue;
    }
    if (has_positions) {
      positions.emplace(msg.name[i], msg.position[i]);
    }
  }

  TFMessage out;
  for (const std::size_t index : moving_) {
    const Joint & joint = model_.joints[index];
    const auto it = positions.find(joint.name);
    if (it == positions.end()) {
      continue;
    }
    seen_.insert(joint.name);
    if (outside_limits(joint, it->second)) {
      outside_limits_.insert(joint.name);
    } else {
      outside_limits_.erase(joint.name);
    }
    auto transform = to_msg(joint, joint_transform(joint, it->second));
    transform.header.stamp = msg.header.stamp;
    out.transforms.push_back(transform);
  }
  if (!out.transforms.empty()) {
    tf_pub_->publish(out);
    ++tf_count_;
  }
}

void DescriptionPublisherNode::publish_heartbeat()
{
  Heartbeat message;
  message.header.stamp = now();
  message.node = get_name();
  std::ostringstream detail;
  if (!error_.empty()) {
    message.status = Heartbeat::ERROR;
    detail << error_;
  } else if (!unknown_.empty() || !outside_limits_.empty()) {
    message.status = Heartbeat::WARN;
    if (!unknown_.empty()) {
      detail << "/joint_states has joints the URDF doesn't move: " << join(unknown_);
    }
    if (!outside_limits_.empty()) {
      detail << (unknown_.empty() ? "" : "; ") << "outside the URDF limits: " << join(outside_limits_);
    }
  } else if (!last_joint_states_) {
    message.status = Heartbeat::OK;
    detail << "waiting for /joint_states";
  } else {
    message.status = Heartbeat::OK;
    const double age = (steady_clock_.now() - *last_joint_states_).seconds();
    detail << moving_.size() << " moving and " << model_.joints.size() - moving_.size() << " fixed joints, "
           << tf_count_ << " /tf messages, last /joint_states " << static_cast<int>(age * 1000.0) << " ms ago";
    if (seen_.size() < moving_.size()) {
      std::set<std::string> missing;
      for (const std::size_t index : moving_) {
        if (seen_.count(model_.joints[index].name) == 0) {
          missing.insert(model_.joints[index].name);
        }
      }
      detail << "; no position yet for " << join(missing);
    }
  }
  message.detail = detail.str();
  heartbeat_pub_->publish(message);
}

}  // namespace delivery_bot_description_publisher
