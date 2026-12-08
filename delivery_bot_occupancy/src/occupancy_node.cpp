#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <unistd.h>

#include <delivery_bot_interfaces/msg/heartbeat.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "delivery_bot_occupancy/grid.hpp"
#include "delivery_bot_occupancy/transforms.hpp"

namespace delivery_bot_occupancy
{

using delivery_bot_interfaces::msg::Heartbeat;
using sensor_msgs::msg::PointCloud2;

class OccupancyNode : public rclcpp::Node
{
public:
  OccupancyNode()
  : Node("occupancy")
  {
    GridParameters p;
    p.resolution = declare_parameter("resolution", p.resolution);
    p.width = integer_parameter("local_width", p.width);
    p.height = integer_parameter("local_height", p.height);
    p.max_range = declare_parameter("max_range", p.max_range);
    p.hit = static_cast<float>(declare_parameter("hit_log_odds", static_cast<double>(p.hit)));
    p.miss = static_cast<float>(declare_parameter("miss_log_odds", static_cast<double>(p.miss)));
    p.min_odds = static_cast<float>(declare_parameter("min_log_odds", static_cast<double>(p.min_odds)));
    p.max_odds = static_cast<float>(declare_parameter("max_log_odds", static_cast<double>(p.max_odds)));
    local_ = std::make_unique<Grid>(p, true);
    const auto mapping = declare_parameter("mapping", std::string("local"));
    if (mapping != "local" && mapping != "full") {
      throw std::invalid_argument("mapping must be local or full");
    }
    if (mapping == "full") {
      p.width = integer_parameter("global_width", 2000);
      p.height = integer_parameter("global_height", 2000);
      const auto x = integer_parameter("global_origin_x_cells", -1000);
      const auto y = integer_parameter("global_origin_y_cells", -1000);
      global_ = std::make_unique<Grid>(p, false, x, y);
      global_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/occupancy/global", 1);
      save_path_ = declare_parameter("save_path", std::string("occupancy_map"));
      save_service_ = create_service<std_srvs::srv::Trigger>(
        "/occupancy/save_map", [this](
                                 const std::shared_ptr<std_srvs::srv::Trigger::Request>,        // NOLINT
                                 std::shared_ptr<std_srvs::srv::Trigger::Response> response) {  // NOLINT
          save(*response);
        });
    }
    stereo_enabled_ = declare_parameter("stereo_enabled", false);
    const double tolerance = declare_parameter("tf_tolerance", 0.2);
    const double heartbeat_period = declare_parameter("heartbeat_period", 0.25);
    const double publish_period = declare_parameter("publish_period", 0.2);
    const double global_publish_period = declare_parameter("global_publish_period", 1.0);
    if (
      !std::isfinite(tolerance) || tolerance < 0 || tolerance > 10 || !std::isfinite(heartbeat_period) ||
      heartbeat_period <= 0 || !std::isfinite(publish_period) || publish_period <= 0 ||
      !std::isfinite(global_publish_period) || global_publish_period <= 0) {
      throw std::invalid_argument("invalid timer or TF tolerance");
    }
    tolerance_ns_ = static_cast<std::int64_t>(tolerance * 1e9);
    rcl_jump_threshold_t jump_threshold{};
    jump_threshold.min_backward.nanoseconds = -1;
    jump_threshold.on_clock_change = true;
    clock_jump_handler_ = get_clock()->create_jump_callback(
      nullptr, [this](const rcl_time_jump_t &) { clock_reset_.store(true); }, jump_threshold);
    lidar_frame_ = declare_parameter("lidar_frame", std::string("lidar_link"));
    stereo_frame_ = declare_parameter("stereo_frame", std::string("stereo_left_camera_optical_frame"));
    tf_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", 100, [this](const tf2_msgs::msg::TFMessage & message) { receive_tf(message, false); });
    tf_static_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(100).reliable().transient_local(),
      [this](const tf2_msgs::msg::TFMessage & message) { receive_tf(message, true); });
    lidar_ = create_subscription<PointCloud2>(
      "/perception/points", rclcpp::SensorDataQoS(),
      [this](const PointCloud2 & cloud) { receive_cloud(cloud, lidar_frame_); });
    clearing_ = create_subscription<PointCloud2>(
      "/perception/clearing_points", rclcpp::SensorDataQoS(),
      [this](const PointCloud2 & cloud) { receive_cloud(cloud, lidar_frame_, true); });
    if (stereo_enabled_) {
      stereo_ = create_subscription<PointCloud2>(
        "/stereo/points", rclcpp::SensorDataQoS(),
        [this](const PointCloud2 & cloud) { receive_cloud(cloud, stereo_frame_); });
    }
    local_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/occupancy/local", 10);
    heartbeat_ = create_publisher<Heartbeat>("/heartbeat", 10);
    timer_ = create_wall_timer(std::chrono::duration<double>(heartbeat_period), [this] { heartbeat(); });
    publish_timer_ = create_wall_timer(std::chrono::duration<double>(publish_period), [this] { publish(); });
    if (global_) {
      global_publish_timer_ = create_wall_timer(std::chrono::duration<double>(global_publish_period), [this] {
        if (!updated_ || global_publisher_->get_subscription_count() == 0) {
          return;
        }
        if (global_snapshot_.data.empty() || global_snapshot_update_ != last_update_) {
          global_snapshot_ = message(*global_);
          global_snapshot_update_ = last_update_;
        }
        global_publisher_->publish(global_snapshot_);
      });
    }
  }

private:
  int integer_parameter(const std::string & name, int default_value)
  {
    const auto value = declare_parameter<std::int64_t>(name, default_value);
    if (value < std::numeric_limits<int>::min() || value > std::numeric_limits<int>::max()) {
      throw std::invalid_argument(name + " is outside the supported range");
    }
    return static_cast<int>(value);
  }

  static std::int64_t nanos(const builtin_interfaces::msg::Time & time)
  {
    return static_cast<std::int64_t>(time.sec) * 1'000'000'000LL + time.nanosec;
  }

  // ROS logging macros contribute branches to the complexity metric.
  // NOLINTNEXTLINE(readability-function-cognitive-complexity)
  void receive_tf(const tf2_msgs::msg::TFMessage & message, bool fixed)
  {
    for (const auto & t : message.transforms) {
      const auto & q = t.transform.rotation;
      const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      if (!std::isfinite(norm) || norm < 1e-12) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring invalid TF quaternion");
        continue;
      }
      const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y) / norm, 1 - 2 * (q.y * q.y + q.z * q.z) / norm);
      transforms_.insert(
        t.header.frame_id, t.child_frame_id, {t.transform.translation.x, t.transform.translation.y, yaw},
        nanos(t.header.stamp), fixed);
    }
  }

  bool points(const PointCloud2 & cloud, std::vector<Point> & out)  // NOLINT(readability-function-cognitive-complexity)
  {
    std::array<std::uint32_t, 3> offsets = {UINT32_MAX, UINT32_MAX, UINT32_MAX};
    for (const auto & field : cloud.fields) {
      if (field.datatype != sensor_msgs::msg::PointField::FLOAT32 || field.count != 1) {
        continue;
      }
      if (field.name == "x") {
        offsets[0] = field.offset;
      } else if (field.name == "y") {
        offsets[1] = field.offset;
      } else if (field.name == "z") {
        offsets[2] = field.offset;
      }
    }
    if (
      cloud.is_bigendian || cloud.point_step < 4 || offsets[0] > cloud.point_step - 4 ||
      offsets[1] > cloud.point_step - 4 || offsets[2] > cloud.point_step - 4 ||
      static_cast<std::uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
      static_cast<std::uint64_t>(cloud.height) * cloud.row_step > cloud.data.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring malformed or unsupported point cloud");
      return false;
    }
    out.clear();
    out.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
    for (std::uint32_t y = 0; y < cloud.height; ++y) {
      for (std::uint32_t x = 0; x < cloud.width; ++x) {
        const auto * data = cloud.data.data() + static_cast<std::size_t>(y) * cloud.row_step +
                            static_cast<std::size_t>(x) * cloud.point_step;
        std::array<float, 3> xyz{};
        for (std::size_t i = 0; i < xyz.size(); ++i) {
          std::memcpy(&xyz[i], data + offsets[i], sizeof(float));
        }
        if (std::isfinite(xyz[0]) && std::isfinite(xyz[1]) && std::isfinite(xyz[2])) {
          out.push_back({xyz[0], xyz[1]});
        }
      }
    }
    return true;
  }

  // NOLINTNEXTLINE(readability-function-cognitive-complexity)
  void receive_cloud(const PointCloud2 & cloud, const std::string & sensor_frame, bool free_only = false)
  {
    received_cloud_ = true;
    if (cloud.header.frame_id != "base_link") {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Cloud must be in base_link, got '%s'", cloud.header.frame_id.c_str());
      return;
    }
    Pose robot;
    Pose sensor;
    const auto stamp = nanos(cloud.header.stamp);
    if (clock_reset_.exchange(false)) {
      have_last_cloud_stamp_ = false;
    }
    if (have_last_cloud_stamp_ && stamp < nanos(last_stamp_)) {
      return;
    }
    if (
      !transforms_.lookup("map", "base_link", stamp, tolerance_ns_, robot) ||
      !transforms_.lookup("base_link", sensor_frame, stamp, tolerance_ns_, sensor)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for map and sensor transforms");
      return;
    }
    if (!points(cloud, hits_)) {
      return;
    }
    const double c = std::cos(robot.yaw);
    const double s = std::sin(robot.yaw);
    for (auto & point : hits_) {
      const double x = point.x;
      point.x = robot.x + c * x - s * point.y;
      point.y = robot.y + s * x + c * point.y;
    }
    const auto world_sensor = compose(robot, sensor);
    if (!std::isfinite(world_sensor.x) || !std::isfinite(world_sensor.y)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring invalid sensor origin");
      return;
    }
    try {
      local_->center(robot.x, robot.y);
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring pose: %s", error.what());
      return;
    }
    local_->update({world_sensor.x, world_sensor.y}, hits_, free_only);
    if (global_) {
      global_->update({world_sensor.x, world_sensor.y}, hits_, free_only);
    }
    last_stamp_ = cloud.header.stamp;
    have_last_cloud_stamp_ = true;
    last_update_ = std::chrono::steady_clock::now();
    updated_ = true;
  }

  nav_msgs::msg::OccupancyGrid message(const Grid & grid) const
  {
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.frame_id = "map";
    msg.header.stamp = last_stamp_;
    msg.info.resolution = static_cast<float>(grid.params().resolution);
    msg.info.width = static_cast<std::uint32_t>(grid.params().width);
    msg.info.height = static_cast<std::uint32_t>(grid.params().height);
    msg.info.origin.position.x = grid.origin_x() * grid.params().resolution;
    msg.info.origin.position.y = grid.origin_y() * grid.params().resolution;
    msg.info.origin.orientation.w = 1;
    msg.data = grid.cells();
    return msg;
  }

  void publish()
  {
    if (!updated_) {
      return;
    }
    local_publisher_->publish(message(*local_));
  }

  void heartbeat()
  {
    Heartbeat msg;
    msg.header.stamp = now();
    msg.node = get_name();
    const bool stale =
      received_cloud_ && (!updated_ || std::chrono::steady_clock::now() - last_update_ > std::chrono::seconds(2));
    msg.status = stale ? Heartbeat::WARN : Heartbeat::OK;
    msg.detail = !updated_ || stale ? "Waiting for point clouds and transforms" : "Mapping point clouds";
    heartbeat_->publish(msg);
  }

  void save(std_srvs::srv::Trigger::Response & response)
  {
    if (!updated_) {
      response.message = "No map updates have been received";
      return;
    }
    const auto cells = global_->cells();
    if (std::none_of(cells.begin(), cells.end(), [](std::int8_t value) { return value >= 0; })) {
      response.message = "No global map cells have been observed";
      return;
    }
    const auto & p = global_->params();
    const std::string yaml_path = save_path_ + ".yaml";
    std::string pgm_path = save_path_ + ".XXXXXX.pgm";
    const int pgm_fd = mkstemps(pgm_path.data(), 4);
    if (pgm_fd < 0) {
      response.message = "Cannot create image for " + yaml_path;
      return;
    }
    FILE * pgm = fdopen(pgm_fd, "wb");
    if (pgm == nullptr) {
      close(pgm_fd);
      std::remove(pgm_path.c_str());
      response.message = "Cannot open " + pgm_path;
      return;
    }
    bool pgm_ok = std::fprintf(pgm, "P5\n%d %d\n255\n", p.width, p.height) >= 0;
    for (int y = p.height - 1; y >= 0 && pgm_ok; --y) {
      for (int x = 0; x < p.width && pgm_ok; ++x) {
        const auto value = cells[static_cast<std::size_t>(y) * p.width + x];
        unsigned char pixel = 254;
        if (value < 0) {
          pixel = 205;
        } else if (value > 50) {
          pixel = 0;
        }
        if (std::fputc(pixel, pgm) == EOF) {
          pgm_ok = false;
        }
      }
    }
    if (std::fclose(pgm) != 0) {
      pgm_ok = false;
    }
    if (!pgm_ok) {
      std::remove(pgm_path.c_str());
      response.message = "Failed writing " + pgm_path;
      return;
    }
    std::string yaml_temp = yaml_path + ".XXXXXX";
    const int yaml_fd = mkstemp(yaml_temp.data());
    if (yaml_fd < 0) {
      std::remove(pgm_path.c_str());
      response.message = "Cannot create temporary file for " + yaml_path;
      return;
    }
    FILE * yaml = fdopen(yaml_fd, "w");
    if (yaml == nullptr) {
      close(yaml_fd);
      std::remove(yaml_temp.c_str());
      std::remove(pgm_path.c_str());
      response.message = "Cannot open temporary file for " + yaml_path;
      return;
    }
    const auto separator = pgm_path.find_last_of("/\\");
    const auto filename = separator == std::string::npos ? pgm_path : pgm_path.substr(separator + 1);
    std::ostringstream metadata;
    metadata << "image: " << std::quoted(filename) << "\nresolution: " << std::setprecision(17) << p.resolution
             << "\norigin: [" << global_->origin_x() * p.resolution << ", " << global_->origin_y() * p.resolution
             << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.1\n";
    const auto text = metadata.str();
    bool yaml_ok = std::fwrite(text.data(), 1, text.size(), yaml) == text.size();
    if (std::fclose(yaml) != 0) {
      yaml_ok = false;
    }
    if (!yaml_ok || std::rename(yaml_temp.c_str(), yaml_path.c_str()) != 0) {
      std::remove(yaml_temp.c_str());
      std::remove(pgm_path.c_str());
      response.message = "Failed writing " + yaml_path;
      return;
    }
    response.success = true;
    response.message = "Saved " + yaml_path;
  }

  std::unique_ptr<Grid> local_;
  std::unique_ptr<Grid> global_;
  Transforms transforms_;
  std::vector<Point> hits_;
  std::string lidar_frame_;
  std::string stereo_frame_;
  std::string save_path_;
  std::int64_t tolerance_ns_ = 0;
  bool stereo_enabled_ = false;
  bool received_cloud_ = false;
  bool updated_ = false;
  bool have_last_cloud_stamp_ = false;
  std::atomic<bool> clock_reset_{false};
  rclcpp::JumpHandler::SharedPtr clock_jump_handler_;
  builtin_interfaces::msg::Time last_stamp_;
  std::chrono::steady_clock::time_point last_update_;
  std::chrono::steady_clock::time_point global_snapshot_update_;
  nav_msgs::msg::OccupancyGrid global_snapshot_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_;
  rclcpp::Subscription<PointCloud2>::SharedPtr lidar_;
  rclcpp::Subscription<PointCloud2>::SharedPtr clearing_;
  rclcpp::Subscription<PointCloud2>::SharedPtr stereo_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr local_publisher_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr global_publisher_;
  rclcpp::Publisher<Heartbeat>::SharedPtr heartbeat_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr global_publish_timer_;
};

}  // namespace delivery_bot_occupancy

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<delivery_bot_occupancy::OccupancyNode>());
  rclcpp::shutdown();
  return 0;
}
