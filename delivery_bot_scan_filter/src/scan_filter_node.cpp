// Cleans the LiDAR scans and publishes obstacle points in base_link (delivery_bot_core#9).
// /scan -> /scan/filtered (same frame) and /perception/points (PointCloud2 in base_link). /imu and /odom give the
// base's roll and pitch for the ground stage (delivery_bot_core#69).

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <delivery_bot_interfaces/msg/heartbeat.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "delivery_bot_scan_filter/scan_filter.hpp"
#include "delivery_bot_scan_filter/tilt_estimator.hpp"

namespace delivery_bot_scan_filter
{

using delivery_bot_interfaces::msg::Heartbeat;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

constexpr double kDegToRad = 0.017453292519943295;

double to_seconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
}

class ScanFilterNode : public rclcpp::Node
{
public:
  ScanFilterNode()
  : Node("scan_filter")
  {
    const double period = declare_parameter("heartbeat_period", 0.25);
    base_frame_ = declare_parameter("base_frame", std::string("base_link"));
    stale_timeout_ = declare_parameter("stale_timeout", 2.0);
    // How a removed beam is marked in /scan/filtered: "inf" (REP 117, no return) or "nan".
    removed_as_nan_ = declare_parameter("removed_value", std::string("inf")) == "nan";
    // Used until base_link -> lidar_link is available (the URDF mounting point).
    fallback_pose_.x = declare_parameter("lidar_fallback_x", 0.455);
    fallback_pose_.y = declare_parameter("lidar_fallback_y", 0.0);
    fallback_pose_.z = declare_parameter("lidar_fallback_z", 0.5146);
    fallback_pose_.yaw = declare_parameter("lidar_fallback_yaw", 0.0);

    filter_.set_params(read_filter_params());
    TiltEstimatorParams tilt;
    tilt.tau = declare_parameter("tilt.tau", tilt.tau);
    tilt.accel_gate = declare_parameter("tilt.accel_gate", tilt.accel_gate);
    tilt.odom_accel_tau = declare_parameter("tilt.odom_accel_tau", tilt.odom_accel_tau);
    tilt.quiet_accel = declare_parameter("tilt.quiet_accel", tilt.quiet_accel);
    tilt.jerk_gate = declare_parameter("tilt.jerk_gate", tilt.jerk_gate);
    tilt.quiet_hold = declare_parameter("tilt.quiet_hold", tilt.quiet_hold);
    tilt_.set_params(tilt);
    // Without /imu for this long (steady clock) the ground stage assumes a level base.
    imu_timeout_ = declare_parameter("tilt.imu_timeout", 0.5);

    tf_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", 100, [this](const tf2_msgs::msg::TFMessage & message) { on_tf(message); });
    tf_static_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(100).reliable().transient_local(),
      [this](const tf2_msgs::msg::TFMessage & message) { on_tf(message); });
    scan_publisher_ = create_publisher<LaserScan>("/scan/filtered", 10);
    points_publisher_ = create_publisher<PointCloud2>("/perception/points", 10);
    clearing_publisher_ = create_publisher<PointCloud2>("/perception/clearing_points", 10);
    heartbeat_publisher_ = create_publisher<Heartbeat>("/heartbeat", 10);
    imu_subscription_ =
      create_subscription<Imu>("/imu", rclcpp::SensorDataQoS(), [this](const Imu & imu) { on_imu(imu); });
    odom_subscription_ = create_subscription<Odometry>("/odom", 10, [this](const Odometry & odom) { on_odom(odom); });
    scan_subscription_ = create_subscription<LaserScan>(
      "/scan", rclcpp::SensorDataQoS(), [this](const LaserScan & scan) { on_scan(scan); });
    last_scan_ = std::chrono::steady_clock::now();
    // A wall timer runs on the steady clock. With use_sim_time, ROS timers stop without /clock.
    timer_ = create_wall_timer(std::chrono::duration<double>(period), [this] { publish_heartbeat(); });
  }

private:
  // ROS logging macros expand into branches counted by clang-tidy.
  ScanFilterParams read_filter_params()  // NOLINT(readability-function-cognitive-complexity)
  {
    ScanFilterParams p;
    p.range_enabled = declare_parameter("range.enabled", p.range_enabled);
    p.min_range = declare_parameter("range.min", p.min_range);
    p.max_range = declare_parameter("range.max", p.max_range);

    p.masks_enabled = declare_parameter("masks.enabled", p.masks_enabled);
    // Flat list [start0, end0, start1, end1, ...] in degrees in the lidar frame, counter-clockwise from start to end.
    const auto masks = declare_parameter("masks.sectors_deg", std::vector<double>{});
    for (std::size_t i = 0; i + 1 < masks.size(); i += 2) {
      p.masks.push_back({masks[i] * kDegToRad, masks[i + 1] * kDegToRad});
    }
    if (masks.size() % 2 != 0) {
      RCLCPP_WARN(get_logger(), "masks.sectors_deg has an odd length, ignoring the last value");
    }

    p.footprint_enabled = declare_parameter("footprint.enabled", p.footprint_enabled);
    p.footprint.x_min = declare_parameter("footprint.x_min", p.footprint.x_min);
    p.footprint.x_max = declare_parameter("footprint.x_max", p.footprint.x_max);
    p.footprint.y_min = declare_parameter("footprint.y_min", p.footprint.y_min);
    p.footprint.y_max = declare_parameter("footprint.y_max", p.footprint.y_max);
    p.footprint_padding = declare_parameter("footprint.padding", p.footprint_padding);

    p.ground_enabled = declare_parameter("ground.enabled", p.ground_enabled);
    p.ground_min_height = declare_parameter("ground.min_height", p.ground_min_height);

    p.median_enabled = declare_parameter("median.enabled", p.median_enabled);
    p.median_window = static_cast<int>(declare_parameter("median.window", static_cast<int64_t>(p.median_window)));
    p.median_abs = declare_parameter("median.abs_threshold", p.median_abs);
    p.median_rel = declare_parameter("median.rel_threshold", p.median_rel);

    p.isolation_enabled = declare_parameter("isolation.enabled", p.isolation_enabled);
    p.isolation_window =
      static_cast<int>(declare_parameter("isolation.window", static_cast<int64_t>(p.isolation_window)));
    p.isolation_min_neighbors =
      static_cast<int>(declare_parameter("isolation.min_neighbors", static_cast<int64_t>(p.isolation_min_neighbors)));
    p.isolation_distance = declare_parameter("isolation.distance", p.isolation_distance);
    p.isolation_scale = declare_parameter("isolation.scale", p.isolation_scale);
    return p;
  }

  void on_tf(const tf2_msgs::msg::TFMessage & message)  // NOLINT(readability-function-cognitive-complexity)
  {
    for (const auto & transform : message.transforms) {
      if (transform.header.frame_id != base_frame_ || transform.child_frame_id != "lidar_link") {
        continue;
      }
      const auto & t = transform.transform.translation;
      const auto & q = transform.transform.rotation;
      pose_ = {t.x, t.y, t.z, std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
      if (!tf_found_) {
        RCLCPP_INFO(get_logger(), "Using TF %s -> lidar_link", base_frame_.c_str());
      }
      tf_found_ = true;
    }
  }

  void on_imu(const Imu & imu)
  {
    const auto & w = imu.angular_velocity;
    const auto & a = imu.linear_acceleration;
    tilt_.update_imu(to_seconds(imu.header.stamp), {w.x, w.y, w.z}, {a.x, a.y, a.z});
    last_imu_ = std::chrono::steady_clock::now();
    imu_received_ = true;
  }

  void on_odom(const Odometry & odom)
  {
    tilt_.update_odom(to_seconds(odom.header.stamp), odom.twist.twist.linear.x, odom.twist.twist.angular.z);
  }

  /// True while the tilt estimate is fed by a live /imu.
  bool tilt_live() const
  {
    return imu_received_ && tilt_.initialized() &&
           std::chrono::duration<double>(std::chrono::steady_clock::now() - last_imu_).count() <= imu_timeout_;
  }

  void on_scan(const LaserScan & scan)  // NOLINT(readability-function-cognitive-complexity)
  {
    received_ = true;
    if (
      !std::isfinite(scan.angle_min) || !std::isfinite(scan.angle_increment) || !(scan.angle_increment > 0.0F) ||
      scan.ranges.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Ignoring a scan with invalid angular geometry or no beams");
      return;
    }
    if (scan.header.frame_id != "lidar_link") {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Ignoring scan in unexpected frame '%s'", scan.header.frame_id.c_str());
      return;
    }
    last_scan_ = std::chrono::steady_clock::now();

    const ScanGeometry geometry{scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max};
    if (!tf_found_) {
      RCLCPP_WARN_ONCE(
        get_logger(), "No TF %s -> lidar_link yet, using the lidar_fallback_* parameters", base_frame_.c_str());
    }
    SensorPose pose = tf_found_ ? pose_ : fallback_pose_;
    if (tilt_live()) {
      pose.base_roll = tilt_.roll();
      pose.base_pitch = tilt_.pitch();
    }
    filter_.apply(geometry, pose, scan.ranges, keep_);
    LaserScan filtered = scan;
    const float removed =
      removed_as_nan_ ? std::numeric_limits<float>::quiet_NaN() : std::numeric_limits<float>::infinity();
    const bool has_intensity = scan.intensities.size() == scan.ranges.size();
    for (std::size_t i = 0; i < filtered.ranges.size(); ++i) {
      if (keep_[i] == 0) {
        filtered.ranges[i] = removed;
        if (has_intensity) {
          filtered.intensities[i] = 0.0F;
        }
      }
    }
    scan_publisher_->publish(filtered);

    ScanFilter::to_points(geometry, pose, scan.ranges, scan.intensities, keep_, points_);
    points_publisher_->publish(make_cloud(scan.header.stamp));
    filter_.no_return_points(geometry, pose, scan.ranges, points_);
    if (!points_.empty()) {
      clearing_publisher_->publish(make_cloud(scan.header.stamp));
    }
  }

  PointCloud2 make_cloud(const builtin_interfaces::msg::Time & stamp) const
  {
    PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = base_frame_;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
      4, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32, "z", 1, PointField::FLOAT32, "intensity", 1,
      PointField::FLOAT32);
    modifier.resize(points_.size());
    sensor_msgs::PointCloud2Iterator<float> out_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> out_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> out_z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<float> out_i(cloud, "intensity");
    for (const Point & p : points_) {
      *out_x = p.x;
      *out_y = p.y;
      *out_z = p.z;
      *out_i = p.intensity;
      ++out_x;
      ++out_y;
      ++out_z;
      ++out_i;
    }
    cloud.is_dense = true;
    return cloud;
  }

  void publish_heartbeat()
  {
    Heartbeat message;
    message.header.stamp = now();
    message.node = get_name();
    message.status = Heartbeat::OK;
    const double silence = std::chrono::duration<double>(std::chrono::steady_clock::now() - last_scan_).count();
    if (received_ && silence > stale_timeout_) {
      message.status = Heartbeat::WARN;
      message.detail = "no /scan for " + std::to_string(silence) + " s";
    } else if (received_ && !tf_found_) {
      message.status = Heartbeat::WARN;
      message.detail = "no TF to the lidar, using the fallback pose";
    } else if (received_ && filter_.params().ground_enabled && !tilt_live()) {
      message.status = Heartbeat::WARN;
      message.detail = "no /imu, assuming a level base for the ground filter";
    }
    heartbeat_publisher_->publish(message);
  }

  ScanFilter filter_;
  TiltEstimator tilt_;
  double imu_timeout_{0.5};
  bool imu_received_{false};
  std::chrono::steady_clock::time_point last_imu_;
  std::string base_frame_;
  double stale_timeout_{2.0};
  bool removed_as_nan_{false};
  SensorPose fallback_pose_;
  SensorPose pose_;
  bool tf_found_{false};
  bool received_{false};
  std::chrono::steady_clock::time_point last_scan_;
  std::vector<std::uint8_t> keep_;
  std::vector<Point> points_;

  rclcpp::Subscription<LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Subscription<Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_subscription_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_subscription_;
  rclcpp::Publisher<LaserScan>::SharedPtr scan_publisher_;
  rclcpp::Publisher<PointCloud2>::SharedPtr points_publisher_;
  rclcpp::Publisher<PointCloud2>::SharedPtr clearing_publisher_;
  rclcpp::Publisher<Heartbeat>::SharedPtr heartbeat_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace delivery_bot_scan_filter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<delivery_bot_scan_filter::ScanFilterNode>());
  rclcpp::shutdown();
  return 0;
}
