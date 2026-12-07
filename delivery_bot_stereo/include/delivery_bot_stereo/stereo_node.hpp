#pragma once

#include <array>
#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <delivery_bot_interfaces/msg/heartbeat.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "delivery_bot_stereo/stereo.hpp"

namespace delivery_bot_stereo
{

class StereoNode : public rclcpp::Node
{
public:
  explicit StereoNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_info(int side, const sensor_msgs::msg::CameraInfo & info);
  void on_image(int side, sensor_msgs::msg::Image::ConstSharedPtr image);
  void on_tf(const tf2_msgs::msg::TFMessage & message);
  std::optional<Eigen::Isometry3d> lookup(const std::string & frame) const;
  void process(const sensor_msgs::msg::Image & left, const sensor_msgs::msg::Image & right);
  void heartbeat();

  MatcherParams matcher_;
  double voxel_size_;
  double ground_max_z_;
  double max_depth_;
  std::string base_frame_;
  std::string problem_ = "waiting for stereo images and calibration";
  std::chrono::steady_clock::time_point last_pair_{};
  std::array<std::optional<Camera>, 2> cameras_;
  std::array<std::vector<Pixel>, 2> maps_;
  std::array<std::vector<std::uint8_t>, 2> valid_;
  std::array<std::string, 2> frames_;
  std::deque<std::pair<std::int64_t, std::array<sensor_msgs::msg::Image::ConstSharedPtr, 2>>> pending_;
  std::map<std::string, std::pair<std::string, Eigen::Isometry3d>> transforms_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr disparity_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<delivery_bot_interfaces::msg::Heartbeat>::SharedPtr heartbeat_pub_;
  std::array<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr, 2> image_subs_;
  std::array<rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr, 2> info_subs_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace delivery_bot_stereo
