// side_vision node (delivery_bot_core#33): moving objects in the side cameras -> /perception/side_points.
#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <delivery_bot_interfaces/msg/grid_step_state.hpp>
#include <delivery_bot_interfaces/msg/heartbeat.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "delivery_bot_side_vision/ground_projector.hpp"
#include "delivery_bot_side_vision/motion_detector.hpp"

namespace delivery_bot_side_vision
{

class SideVisionNode : public rclcpp::Node
{
public:
  explicit SideVisionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct Camera
  {
    std::string name;  // "left", "right"
    std::unique_ptr<MotionDetector> detector;
    std::optional<CameraModel> model;
    std::string frame;  // optical frame, from the images
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;
    std::optional<rclcpp::Time> last_image;  // steady time, for the heartbeat
    std::optional<std::int64_t> last_stamp;  // of the last image, to notice a clock reset
  };

  std::vector<std::string> read_parameters();
  void create_cameras(const std::vector<std::string> & names);
  void create_interfaces();
  void on_image(std::size_t index, const sensor_msgs::msg::Image & msg);
  void on_tf(const tf2_msgs::msg::TFMessage & msg);
  void on_state(const delivery_bot_interfaces::msg::GridStepState & msg);
  [[nodiscard]] bool halted_at(std::int64_t stamp) const;
  [[nodiscard]] std::optional<Eigen::Isometry3d> lookup(const std::string & frame) const;
  void flush(std::int64_t newest);
  void publish(std::int64_t stamp, const std::vector<Eigen::Vector3d> & points);
  void publish_heartbeat();

  DetectorParams detector_params_;
  GroundProjectorParams projector_params_;
  std::string base_frame_;
  bool require_halted_ = true;
  std::int64_t pair_timeout_ns_ = 0;
  double heartbeat_period_ = 0.25;

  std::vector<Camera> cameras_;
  std::map<std::string, std::pair<std::string, Eigen::Isometry3d>> parents_;  // child -> (parent, child in parent)
  std::optional<std::uint8_t> state_;
  bool moving_ = false;
  std::int64_t halted_since_ = 0;  // ns, stamp of the last transition out of MOVE_ONE_STEP
  // Detections per stamp of the middle frame, per camera, until every camera has one for that stamp.
  std::map<std::int64_t, std::map<std::size_t, std::vector<Eigen::Vector3d>>> pending_;
  std::size_t last_count_ = 0;
  std::string problem_;  // for the heartbeat: the latest reason a detection couldn't be projected

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
  rclcpp::Publisher<delivery_bot_interfaces::msg::Heartbeat>::SharedPtr heartbeat_pub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
  rclcpp::Subscription<delivery_bot_interfaces::msg::GridStepState>::SharedPtr state_sub_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::Clock steady_{RCL_STEADY_TIME};
};

}  // namespace delivery_bot_side_vision
