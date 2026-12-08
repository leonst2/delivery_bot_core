#include "delivery_bot_stereo/stereo_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <iterator>
#include <limits>
#include <stdexcept>

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace delivery_bot_stereo
{
namespace
{

std::string strip(const std::string & s) { return !s.empty() && s[0] == '/' ? s.substr(1) : s; }

Camera camera_from_info(const sensor_msgs::msg::CameraInfo & info)
{
  if (info.distortion_model != "plumb_bob" && !info.distortion_model.empty()) {
    throw std::invalid_argument("unsupported camera distortion model: " + info.distortion_model);
  }
  if (
    info.binning_x > 1 || info.binning_y > 1 || info.roi.x_offset != 0 || info.roi.y_offset != 0 ||
    (info.roi.width != 0 && info.roi.width != info.width) || (info.roi.height != 0 && info.roi.height != info.height)) {
    throw std::invalid_argument("camera_info binning and region of interest are not supported");
  }
  Camera c;
  c.width = static_cast<int>(info.width);
  c.height = static_cast<int>(info.height);
  c.k = info.k;
  c.r = info.r;
  c.p = info.p;
  c.d = info.d;
  return c;
}

}  // namespace

StereoNode::StereoNode(const rclcpp::NodeOptions & options)
: Node("stereo", options)
{
  matcher_.max_disparity = static_cast<int>(declare_parameter<std::int64_t>("max_disparity", 32));
  matcher_.radius = static_cast<int>(declare_parameter<std::int64_t>("window_radius", 3));
  matcher_.uniqueness = static_cast<int>(declare_parameter<std::int64_t>("uniqueness_percent", 15));
  matcher_.consistency = static_cast<float>(declare_parameter("consistency_pixels", 1.0));
  matcher_.max_cost = static_cast<float>(declare_parameter("max_census_cost", 7.0));
  voxel_size_ = declare_parameter("voxel_size", 0.05);
  ground_max_z_ = declare_parameter("ground_max_z", 0.08);
  max_depth_ = declare_parameter("max_depth", 20.0);
  base_frame_ = declare_parameter("base_frame", std::string("base_link"));
  const double heartbeat_period = declare_parameter("heartbeat_period", 0.25);
  if (
    matcher_.max_disparity < 4 || matcher_.radius < 1 || matcher_.radius > 15 || matcher_.uniqueness < 0 ||
    matcher_.uniqueness > 100 || !std::isfinite(matcher_.consistency) || matcher_.consistency < 0 ||
    !std::isfinite(matcher_.max_cost) || matcher_.max_cost < 0 || matcher_.max_cost > 24 ||
    !std::isfinite(voxel_size_) || voxel_size_ < 0.05 || !std::isfinite(ground_max_z_) || !std::isfinite(max_depth_) ||
    max_depth_ <= 0 || !std::isfinite(heartbeat_period) || heartbeat_period <= 0 || heartbeat_period > 0.5 ||
    base_frame_.empty()) {
    throw std::invalid_argument("invalid stereo parameters");
  }
  disparity_pub_ = create_publisher<sensor_msgs::msg::Image>("/stereo/disparity", rclcpp::SensorDataQoS());
  cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/stereo/points", rclcpp::SensorDataQoS());
  heartbeat_pub_ = create_publisher<delivery_bot_interfaces::msg::Heartbeat>("/heartbeat", 10);
  for (int side = 0; side < 2; ++side) {
    const std::string topic = side == 0 ? "/stereo/left/" : "/stereo/right/";
    image_subs_[side] = create_subscription<sensor_msgs::msg::Image>(
      topic + "image_raw", rclcpp::SensorDataQoS(),
      [this, side](const sensor_msgs::msg::Image::ConstSharedPtr & image) { on_image(side, image); });
    info_subs_[side] = create_subscription<sensor_msgs::msg::CameraInfo>(
      topic + "camera_info", rclcpp::SensorDataQoS(),
      [this, side](const sensor_msgs::msg::CameraInfo & info) { on_info(side, info); });
  }
  tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", 100, [this](const tf2_msgs::msg::TFMessage & msg) { on_tf(msg); });
  tf_static_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf_static", rclcpp::QoS(100).reliable().transient_local(),
    [this](const tf2_msgs::msg::TFMessage & msg) { on_tf(msg); });
  timer_ = create_wall_timer(std::chrono::duration<double>(heartbeat_period), [this] { heartbeat(); });
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
void StereoNode::on_info(int side, const sensor_msgs::msg::CameraInfo & info)
{
  try {
    Camera camera = camera_from_info(info);
    const auto & existing = cameras_[side];
    // Avoid rebuilding the map for camera_info repeated alongside each image.
    if (
      existing && existing->width == camera.width && existing->height == camera.height && existing->k == camera.k &&
      existing->r == camera.r && existing->p == camera.p && existing->d == camera.d &&
      frames_[side] == strip(info.header.frame_id)) {
      return;
    }
    auto map = rectification_map(camera);
    auto valid = rectification_validity(camera, map, matcher_.radius + 2);
    cameras_[side] = std::move(camera);
    maps_[side] = std::move(map);
    valid_[side] = std::move(valid);
    frames_[side] = strip(info.header.frame_id);
  } catch (const std::invalid_argument & e) {
    cameras_[side].reset();
    problem_ = e.what();
    RCLCPP_ERROR(get_logger(), "Invalid camera_info: %s", e.what());
  }
}

void StereoNode::on_tf(const tf2_msgs::msg::TFMessage & message)  // NOLINT(readability-function-cognitive-complexity)
{
  for (const auto & t : message.transforms) {
    const auto & q = t.transform.rotation;
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (!std::isfinite(rotation.norm()) || rotation.norm() < 1e-8) {
      RCLCPP_WARN(get_logger(), "Ignoring invalid TF for %s", t.child_frame_id.c_str());
      continue;
    }
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() =
      Eigen::Vector3d(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
    pose.linear() = rotation.normalized().toRotationMatrix();
    transforms_[strip(t.child_frame_id)] = {strip(t.header.frame_id), pose};
  }
}

std::optional<Eigen::Isometry3d> StereoNode::lookup(const std::string & frame) const
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  std::string current = strip(frame);
  for (int depth = 0; depth < 32 && current != base_frame_; ++depth) {
    const auto it = transforms_.find(current);
    if (it == transforms_.end()) {
      return std::nullopt;
    }
    pose = it->second.second * pose;
    current = it->second.first;
  }
  return current == base_frame_ ? std::optional<Eigen::Isometry3d>(pose) : std::nullopt;
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
void StereoNode::on_image(int side, const sensor_msgs::msg::Image::ConstSharedPtr & image)
{
  const auto stamp = rclcpp::Time(image->header.stamp).nanoseconds();
  auto it =
    std::find_if(pending_.begin(), pending_.end(), [stamp](const auto & entry) { return entry.first == stamp; });
  if (it == pending_.end()) {
    pending_.emplace_back(stamp, std::array<sensor_msgs::msg::Image::ConstSharedPtr, 2>{});
    it = std::prev(pending_.end());
  }
  auto & pair = it->second;
  pair[side] = image;
  if (pair[0] && pair[1]) {
    auto left = pair[0];
    auto right = pair[1];
    pending_.erase(it);
    process(*left, *right);
  }
  while (pending_.size() > 8) {
    pending_.pop_front();
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropping unpaired stereo image");
  }
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
void StereoNode::process(const sensor_msgs::msg::Image & left, const sensor_msgs::msg::Image & right)
{
  const auto & left_camera = cameras_[0];
  const auto & right_camera = cameras_[1];
  if (!left_camera || !right_camera) {
    problem_ = "waiting for camera_info";
    return;
  }
  try {
    if (
      left.encoding != "rgb8" || right.encoding != "rgb8" || left.width != static_cast<unsigned>(left_camera->width) ||
      left.height != static_cast<unsigned>(left_camera->height) ||
      right.width != static_cast<unsigned>(right_camera->width) ||
      right.height != static_cast<unsigned>(right_camera->height) || strip(left.header.frame_id) != frames_[0] ||
      strip(right.header.frame_id) != frames_[1] || left_camera->width != right_camera->width ||
      left_camera->height != right_camera->height) {
      throw std::invalid_argument("image encoding, dimensions, or optical frame do not match camera_info");
    }
    const auto pose = lookup(left.header.frame_id);
    const auto right_pose = lookup(right.header.frame_id);
    if (!pose || !right_pose) {
      problem_ = "missing TF from " + base_frame_ + " to a stereo optical frame";
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", problem_.c_str());
      return;
    }
    Eigen::Matrix3d left_r;
    Eigen::Matrix3d right_r;
    for (int i = 0; i < 9; ++i) {
      left_r(i / 3, i % 3) = left_camera->r[static_cast<std::size_t>(i)];
      right_r(i / 3, i % 3) = right_camera->r[static_cast<std::size_t>(i)];
    }
    const Eigen::Isometry3d left_from_right = pose->inverse() * *right_pose;
    const Eigen::Vector3d rectified_offset = left_r * left_from_right.translation();
    const double baseline = left_camera->p[3] / left_camera->p[0] - right_camera->p[3] / right_camera->p[0];
    if (
      (rectified_offset - Eigen::Vector3d(baseline, 0, 0)).norm() > 0.002 ||
      !(left_r * left_from_right.linear() * right_r.transpose()).isApprox(Eigen::Matrix3d::Identity(), 0.001)) {
      throw std::invalid_argument("TF between optical frames disagrees with stereo camera_info");
    }
    const auto lg = rectify_gray(left.data, static_cast<int>(left.step), *left_camera, maps_[0]);
    const auto rg = rectify_gray(right.data, static_cast<int>(right.step), *right_camera, maps_[1]);
    auto disparity = match(lg, rg, left_camera->width, left_camera->height, matcher_);
    const int width = left_camera->width;
    for (std::size_t i = 0; i < disparity.size(); ++i) {
      if (!std::isfinite(disparity[i])) {
        continue;
      }
      const int x = static_cast<int>(i % static_cast<std::size_t>(width));
      const int right_x = x - static_cast<int>(std::lround(disparity[i]));
      if (
        valid_[0][i] == 0 || right_x < 0 || right_x >= width ||
        valid_[1][i - static_cast<std::size_t>(x) + static_cast<std::size_t>(right_x)] == 0) {
        disparity[i] = std::numeric_limits<float>::quiet_NaN();
      }
    }
    const auto points =
      point_cloud(disparity, *left_camera, *right_camera, *pose, voxel_size_, ground_max_z_, max_depth_);
    sensor_msgs::msg::Image image;
    image.header = left.header;
    image.width = left.width;
    image.height = left.height;
    image.encoding = "32FC1";
    image.is_bigendian = 0;
    image.step = image.width * sizeof(float);
    image.data.resize(disparity.size() * sizeof(float));
    std::memcpy(image.data.data(), disparity.data(), image.data.size());
    disparity_pub_->publish(image);
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = left.header;
    cloud.header.frame_id = base_frame_;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
      3, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1,
      sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (const auto & p : points) {
      *x = p.x();
      *y = p.y();
      *z = p.z();
      ++x;
      ++y;
      ++z;
    }
    cloud.is_dense = true;
    cloud_pub_->publish(cloud);
    last_pair_ = std::chrono::steady_clock::now();
    problem_.clear();
  } catch (const std::invalid_argument & e) {
    problem_ = e.what();
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Stereo processing failed: %s", e.what());
  }
}

void StereoNode::heartbeat()
{
  delivery_bot_interfaces::msg::Heartbeat msg;
  msg.header.stamp = now();
  msg.node = get_name();
  if (problem_.empty() && last_pair_ && std::chrono::steady_clock::now() - *last_pair_ > std::chrono::seconds(2)) {
    problem_ = "stereo images are stale";
  }
  msg.status =
    problem_.empty() ? delivery_bot_interfaces::msg::Heartbeat::OK : delivery_bot_interfaces::msg::Heartbeat::WARN;
  msg.detail = problem_.empty() && !last_pair_ ? "waiting for stereo images and calibration" : problem_;
  heartbeat_pub_->publish(msg);
}

}  // namespace delivery_bot_stereo
