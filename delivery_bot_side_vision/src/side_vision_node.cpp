#include "delivery_bot_side_vision/side_vision_node.hpp"

#include <array>
#include <chrono>
#include <cstring>
#include <functional>
#include <sstream>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace delivery_bot_side_vision
{

using delivery_bot_interfaces::msg::GridStepState;
using delivery_bot_interfaces::msg::Heartbeat;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using tf2_msgs::msg::TFMessage;

namespace
{

constexpr int kMaxTfDepth = 32;
constexpr double kImageStaleSeconds = 1.0;

std::int64_t to_ns(const builtin_interfaces::msg::Time & stamp) { return rclcpp::Time(stamp).nanoseconds(); }

std::string describe(const std::vector<std::string> & cameras, bool require_halted)
{
  std::string text = "side_vision: cameras";
  for (const auto & name : cameras) {
    text += " " + name;
  }
  text += require_halted ? ", detecting while /grid_step/state is not MOVE_ONE_STEP" : ", detecting always";
  return text;
}

std::string strip(const std::string & frame) { return !frame.empty() && frame[0] == '/' ? frame.substr(1) : frame; }

Eigen::Isometry3d to_isometry(const geometry_msgs::msg::Transform & t)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(t.translation.x, t.translation.y, t.translation.z);
  pose.linear() =
    Eigen::Quaterniond(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z).normalized().toRotationMatrix();
  return pose;
}

}  // namespace

SideVisionNode::SideVisionNode(const rclcpp::NodeOptions & options)
: Node("side_vision", options)
{
  cv::setNumThreads(1);  // OpenCV's results must not depend on threading
  const auto names = read_parameters();
  create_cameras(names);
  create_interfaces();
  RCLCPP_INFO(get_logger(), "%s", describe(names, require_halted_).c_str());
}

std::vector<std::string> SideVisionNode::read_parameters()
{
  detector_params_.diff_threshold = static_cast<int>(declare_parameter("diff_threshold", 25));
  detector_params_.blur_kernel = static_cast<int>(declare_parameter("blur_kernel", 1));
  detector_params_.open_kernel = static_cast<int>(declare_parameter("open_kernel", 3));
  detector_params_.close_kernel = static_cast<int>(declare_parameter("close_kernel", 25));
  detector_params_.min_area = static_cast<int>(declare_parameter("min_area", 150));
  detector_params_.max_area = static_cast<int>(declare_parameter("max_area", 150000));
  detector_params_.min_height = static_cast<int>(declare_parameter("min_height", 20));
  detector_params_.max_aspect = declare_parameter("max_aspect", 4.0);
  detector_params_.combine_or = declare_parameter("combine_or", true);
  detector_params_.use_color = declare_parameter("use_color", true);
  detector_params_.validate();
  projector_params_.min_range = declare_parameter("min_range", 2.0);
  projector_params_.max_range = declare_parameter("max_range", 12.0);
  base_frame_ = declare_parameter("base_frame", std::string("base_link"));
  require_halted_ = declare_parameter("require_halted", true);
  pair_timeout_ns_ = static_cast<std::int64_t>(declare_parameter("pair_timeout", 0.15) * 1e9);
  heartbeat_period_ = declare_parameter("heartbeat_period", 0.25);
  return declare_parameter("cameras", std::vector<std::string>{"left", "right"});
}

void SideVisionNode::create_cameras(const std::vector<std::string> & names)
{
  const auto sensor_qos = rclcpp::SensorDataQoS();
  cameras_.resize(names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    Camera & camera = cameras_[i];
    camera.name = names[i];
    camera.detector = std::make_unique<MotionDetector>(detector_params_);
    camera.image_sub = create_subscription<Image>(
      "/mono/" + names[i] + "/image_raw", sensor_qos, [this, i](const Image & msg) { on_image(i, msg); });
    camera.info_sub = create_subscription<CameraInfo>(
      "/mono/" + names[i] + "/camera_info", sensor_qos,
      [this, i](const CameraInfo & msg) { cameras_[i].model = CameraModel::from_camera_info(msg.k, msg.d); });
  }
}

void SideVisionNode::create_interfaces()
{
  points_pub_ = create_publisher<PointCloud2>("/perception/side_points", rclcpp::SensorDataQoS().keep_last(5));
  heartbeat_pub_ = create_publisher<Heartbeat>("/heartbeat", 10);
  tf_sub_ = create_subscription<TFMessage>("/tf", 100, [this](const TFMessage & msg) { on_tf(msg); });
  tf_static_sub_ = create_subscription<TFMessage>(
    "/tf_static", rclcpp::QoS(100).reliable().transient_local(), [this](const TFMessage & msg) { on_tf(msg); });
  state_sub_ = create_subscription<GridStepState>(
    "/grid_step/state", rclcpp::QoS(1).reliable().transient_local(),
    [this](const GridStepState & msg) { on_state(msg); });
  // A wall timer runs on the steady clock. With use_sim_time, ROS timers stop without /clock.
  heartbeat_timer_ =
    create_wall_timer(std::chrono::duration<double>(heartbeat_period_), [this] { publish_heartbeat(); });
}

void SideVisionNode::on_state(const GridStepState & msg)
{
  const bool moving = msg.state == GridStepState::MOVE_ONE_STEP;
  if (moving && !moving_) {
    for (auto & camera : cameras_) {
      camera.detector->reset();
    }
    pending_.clear();
  }
  if (!moving && (moving_ || !state_)) {
    halted_since_ = to_ns(msg.header.stamp);
  }
  moving_ = moving;
  state_ = msg.state;
}

bool SideVisionNode::halted_at(std::int64_t stamp) const
{
  if (!require_halted_) {
    return true;
  }
  return state_.has_value() && !moving_ && stamp >= halted_since_;
}

void SideVisionNode::on_tf(const TFMessage & msg)
{
  for (const auto & t : msg.transforms) {
    parents_[strip(t.child_frame_id)] = {strip(t.header.frame_id), to_isometry(t.transform)};
  }
}

std::optional<Eigen::Isometry3d> SideVisionNode::lookup(const std::string & frame) const
{
  Eigen::Isometry3d base_from_frame = Eigen::Isometry3d::Identity();
  std::string current = strip(frame);
  for (int depth = 0; depth < kMaxTfDepth && current != base_frame_; ++depth) {
    const auto entry = parents_.find(current);
    if (entry == parents_.end()) {
      return std::nullopt;
    }
    base_from_frame = entry->second.second * base_from_frame;
    current = entry->second.first;
  }
  if (current != base_frame_) {
    return std::nullopt;
  }
  return base_from_frame;
}

void SideVisionNode::on_image(std::size_t index, const Image & msg)
{
  Camera & camera = cameras_[index];
  camera.last_image = steady_.now();
  camera.frame = strip(msg.header.frame_id);
  const std::int64_t stamp = to_ns(msg.header.stamp);
  if (camera.last_stamp && stamp <= *camera.last_stamp) {
    // Clock reset (simulation reset) or a repeated image: older frames are from another timeline.
    camera.detector->reset();
    pending_.clear();
  }
  camera.last_stamp = stamp;
  if (!halted_at(stamp)) {
    return;
  }

  // Wrap the message's pixels (no copy); OpenCV only reads them.
  const int rows = static_cast<int>(msg.height);
  const int cols = static_cast<int>(msg.width);
  // cv::Mat has no const view; these views are only read (cvtColor writes into a new matrix).
  auto * data = const_cast<std::uint8_t *>(msg.data.data());  // NOLINT(cppcoreguidelines-pro-type-const-cast)
  cv::Mat frame;
  if (msg.encoding == "rgb8") {
    frame = cv::Mat(rows, cols, CV_8UC3, data, msg.step);
  } else if (msg.encoding == "bgr8") {
    cv::cvtColor(cv::Mat(rows, cols, CV_8UC3, data, msg.step), frame, cv::COLOR_BGR2RGB);
  } else if (msg.encoding == "mono8") {
    frame = cv::Mat(rows, cols, CV_8UC1, data, msg.step);
  } else {
    problem_ = "unsupported encoding " + msg.encoding + " on " + camera.name;
    return;
  }

  const auto detection = camera.detector->add(frame, stamp);
  if (!detection) {
    return;
  }
  if (!camera.model) {
    problem_ = "no camera_info for " + camera.name;
    return;
  }
  const auto base_from_optical = lookup(camera.frame);
  if (!base_from_optical) {
    problem_ = "no TF " + base_frame_ + " -> " + camera.frame;
    return;
  }
  problem_.clear();
  const GroundProjector projector(*camera.model, *base_from_optical, projector_params_);
  std::vector<Eigen::Vector3d> points;
  for (const auto & blob : detection->blobs) {
    if (const auto point = projector.project(blob.contact)) {
      points.push_back(*point);
    }
  }
  pending_[detection->stamp][index] = std::move(points);
  flush(detection->stamp);
}

void SideVisionNode::flush(std::int64_t newest)
{
  // In stamp order: complete sets, and sets the other camera hasn't completed within pair_timeout.
  for (auto it = pending_.begin(); it != pending_.end();) {
    const bool complete = it->second.size() == cameras_.size();
    if (!complete && it->first >= newest - pair_timeout_ns_) {
      break;
    }
    std::vector<Eigen::Vector3d> points;
    for (const auto & entry : it->second) {  // camera index order
      points.insert(points.end(), entry.second.begin(), entry.second.end());
    }
    publish(it->first, points);
    it = pending_.erase(it);
  }
}

void SideVisionNode::publish(std::int64_t stamp, const std::vector<Eigen::Vector3d> & points)
{
  PointCloud2 cloud;
  cloud.header.stamp = rclcpp::Time(stamp, RCL_ROS_TIME);
  cloud.header.frame_id = base_frame_;
  cloud.height = 1;
  cloud.width = static_cast<std::uint32_t>(points.size());
  const std::array<const char *, 3> names{"x", "y", "z"};
  for (std::uint32_t i = 0; i < names.size(); ++i) {
    PointField field;
    field.name = names[i];
    field.offset = 4 * i;
    field.datatype = PointField::FLOAT32;
    field.count = 1;
    cloud.fields.push_back(field);
  }
  cloud.is_bigendian = false;
  cloud.point_step = 12;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.is_dense = true;
  cloud.data.resize(cloud.row_step);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const std::array<float, 3> xyz{
      static_cast<float>(points[i].x()), static_cast<float>(points[i].y()), static_cast<float>(points[i].z())};
    std::memcpy(&cloud.data[i * cloud.point_step], xyz.data(), sizeof(xyz));
  }
  last_count_ = points.size();
  points_pub_->publish(cloud);
}

void SideVisionNode::publish_heartbeat()
{
  Heartbeat message;
  message.header.stamp = now();
  message.node = get_name();
  // Missing inputs are OK (detail says so), like the other nodes; WARN only when detections can't be projected.
  std::vector<std::string> waiting;
  const rclcpp::Time now_steady = steady_.now();
  for (const auto & camera : cameras_) {
    if (!camera.last_image || (now_steady - *camera.last_image).seconds() > kImageStaleSeconds) {
      waiting.push_back("images from " + camera.name);
    }
  }
  if (require_halted_ && !state_) {
    waiting.emplace_back("/grid_step/state");
  }
  std::ostringstream detail;
  if (!problem_.empty()) {
    message.status = Heartbeat::WARN;
    detail << problem_;
  } else if (!waiting.empty()) {
    message.status = Heartbeat::OK;
    detail << "waiting for ";
    for (std::size_t i = 0; i < waiting.size(); ++i) {
      detail << (i > 0 ? ", " : "") << waiting[i];
    }
  } else {
    message.status = Heartbeat::OK;
    detail << (moving_ ? "moving" : "halted") << ", " << last_count_ << " detections in the last cloud";
  }
  message.detail = detail.str();
  heartbeat_pub_->publish(message);
}

}  // namespace delivery_bot_side_vision
