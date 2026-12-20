// Layered costmap node (delivery_bot_core#14): /costmap/global and the rolling /costmap/local from the static map,
// the rolling occupancy grid and the tracked obstacles. /costmap/update rebuilds both once every observation received
// before the call has arrived (see update_barrier.hpp); update_period > 0 also rebuilds them periodically.
// /map/zones (delivery_bot_core#65) makes the cells of forbidden zones lethal in the static layer.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <delivery_bot_interfaces/msg/heartbeat.hpp>
#include <delivery_bot_interfaces/msg/tracked_obstacle_array.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "delivery_bot_costmap/costmap2d.hpp"
#include "delivery_bot_costmap/layers.hpp"
#include "delivery_bot_costmap/update_barrier.hpp"

namespace delivery_bot_costmap
{

using delivery_bot_interfaces::msg::Heartbeat;
using delivery_bot_interfaces::msg::TrackedObstacleArray;
using nav_msgs::msg::OccupancyGrid;
using sensor_msgs::msg::PointCloud2;
using std_srvs::srv::Trigger;

namespace
{

constexpr double kPlanarYawTolerance = 1e-6;

std::int64_t nanos(const builtin_interfaces::msg::Time & time)
{
  return static_cast<std::int64_t>(time.sec) * 1'000'000'000LL + time.nanosec;
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

/// The grid of an OccupancyGrid message; nullopt (with `error`) for a rotated or malformed grid.
std::optional<Grid> from_message(const OccupancyGrid & message, std::string & error)
{
  const auto & info = message.info;
  if (std::abs(yaw_of(info.origin.orientation)) > kPlanarYawTolerance) {
    error = "origin yaw must be 0";
    return std::nullopt;
  }
  try {
    return Grid(
      static_cast<int>(info.width), static_cast<int>(info.height), info.resolution, info.origin.position.x,
      info.origin.position.y, std::vector<std::int8_t>(message.data.begin(), message.data.end()));
  } catch (const std::exception & e) {
    error = e.what();
    return std::nullopt;
  }
}

OccupancyGrid to_message(const Grid & grid, const std::string & frame, const builtin_interfaces::msg::Time & stamp)
{
  OccupancyGrid message;
  message.header.frame_id = frame;
  message.header.stamp = stamp;
  message.info.map_load_time = stamp;
  message.info.resolution = static_cast<float>(grid.resolution());
  message.info.width = static_cast<std::uint32_t>(grid.width());
  message.info.height = static_cast<std::uint32_t>(grid.height());
  message.info.origin.position.x = grid.origin_x();
  message.info.origin.position.y = grid.origin_y();
  message.info.origin.orientation.w = 1.0;
  message.data.assign(grid.data().begin(), grid.data().end());
  return message;
}

Track to_track(const delivery_bot_interfaces::msg::TrackedObstacle & obstacle)
{
  Track track;
  track.position = {obstacle.position.x, obstacle.position.y};
  track.predicted = {obstacle.predicted_position.x, obstacle.predicted_position.y};
  track.radius = obstacle.radius;
  track.speed = std::hypot(obstacle.velocity.x, obstacle.velocity.y);
  // Largest eigenvalue of the symmetric 2x2 covariance [a b; b d].
  const double a = obstacle.position_covariance[0];
  const double b = 0.5 * (obstacle.position_covariance[1] + obstacle.position_covariance[2]);
  const double d = obstacle.position_covariance[3];
  const double lambda = 0.5 * (a + d) + std::sqrt(0.25 * (a - d) * (a - d) + b * b);
  track.sigma_max = std::sqrt(std::max(0.0, lambda));
  return track;
}

// The latest planar transform of every frame (x, y, yaw), enough to find map -> base_link. tf2_ros is not part of the
// allowed ROS 2 core.
class PlanarTree
{
public:
  struct Pose
  {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
  };

  void set(const std::string & parent, const std::string & child, const Pose & pose)
  {
    links_[strip(child)] = {strip(parent), pose};
  }

  /// The pose of `frame` in `root` by walking up from `frame`; nullopt if `root` isn't one of its ancestors.
  [[nodiscard]] std::optional<Pose> lookup(const std::string & root, const std::string & frame) const
  {
    Pose pose;  // `frame` in the current ancestor
    std::string current = strip(frame);
    for (std::size_t depth = 0; depth <= links_.size(); ++depth) {
      if (current == strip(root)) {
        return pose;
      }
      const auto it = links_.find(current);
      if (it == links_.end()) {
        return std::nullopt;
      }
      const Pose & p = it->second.pose;  // current in its parent
      const double c = std::cos(p.yaw);
      const double s = std::sin(p.yaw);
      pose = {p.x + c * pose.x - s * pose.y, p.y + s * pose.x + c * pose.y, p.yaw + pose.yaw};
      current = it->second.parent;
    }
    return std::nullopt;  // a loop
  }

private:
  struct Link
  {
    std::string parent;
    Pose pose;
  };

  static std::string strip(const std::string & frame)
  {
    return !frame.empty() && frame.front() == '/' ? frame.substr(1) : frame;
  }

  std::map<std::string, Link> links_;
};

}  // namespace

class CostmapNode : public rclcpp::Node
{
public:
  CostmapNode()
  : Node("costmap"),
    costmap_(read_params()),
    barrier_(declare_parameter("wait_for_tracks", true))
  {
    local_size_ = declare_parameter("local_size", 10.0);
    update_timeout_ = declare_parameter("update_timeout", 2.0);
    map_frame_ = declare_parameter("map_frame", std::string("map"));
    base_frame_ = declare_parameter("base_frame", std::string("base_link"));
    const bool stereo_enabled = declare_parameter("stereo_enabled", false);
    const double update_period = declare_parameter("update_period", 0.0);
    const double heartbeat_period = declare_parameter("heartbeat_period", 0.25);
    zones_enabled_ = declare_parameter("zones.enabled", true);

    // Inputs in one group, updates in a second, heartbeats in a third: an update waiting for its barrier must not
    // block the messages it waits for, nor the heartbeat.
    inputs_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    updates_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    heartbeats_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions in;
    in.callback_group = inputs_;

    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    map_sub_ = create_subscription<OccupancyGrid>("/map", latched, [this](const OccupancyGrid & m) { on_map(m); }, in);
    if (zones_enabled_) {
      zones_sub_ =
        create_subscription<OccupancyGrid>("/map/zones", latched, [this](const OccupancyGrid & m) { on_zones(m); }, in);
    }
    occupancy_sub_ = create_subscription<OccupancyGrid>(
      "/occupancy/local", rclcpp::QoS(1).reliable(), [this](const OccupancyGrid & m) { on_occupancy(m); }, in);
    tracks_sub_ = create_subscription<TrackedObstacleArray>(
      "/tracked_obstacles", rclcpp::QoS(10).reliable(), [this](const TrackedObstacleArray & m) { on_tracks(m); }, in);
    points_sub_ = create_subscription<PointCloud2>(
      "/perception/points", rclcpp::SensorDataQoS(), [this](const PointCloud2 & m) { on_perception(m); }, in);
    if (stereo_enabled) {
      stereo_sub_ = create_subscription<PointCloud2>(
        "/stereo/points", rclcpp::SensorDataQoS(), [this](const PointCloud2 & m) { on_perception(m); }, in);
    }
    tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100), [this](const tf2_msgs::msg::TFMessage & m) { on_tf(m); }, in);
    tf_static_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(100).transient_local().reliable(),
      [this](const tf2_msgs::msg::TFMessage & m) { on_tf(m); }, in);

    global_pub_ = create_publisher<OccupancyGrid>("/costmap/global", latched);
    local_pub_ = create_publisher<OccupancyGrid>("/costmap/local", latched);
    heartbeat_pub_ = create_publisher<Heartbeat>("/heartbeat", 10);

    service_ = create_service<Trigger>(
      "/costmap/update",
      [this](const std::shared_ptr<Trigger::Request> &, const std::shared_ptr<Trigger::Response> & response) {
        on_update_request(*response);
      },
      rclcpp::ServicesQoS(), updates_);
    if (update_period > 0.0) {
      // Wall timers run on the steady clock: with use_sim_time, ROS timers stop without /clock.
      update_timer_ =
        create_wall_timer(std::chrono::duration<double>(update_period), [this] { periodic_update(); }, updates_);
    }
    heartbeat_timer_ =
      create_wall_timer(std::chrono::duration<double>(heartbeat_period), [this] { publish_heartbeat(); }, heartbeats_);
  }

private:
  CostmapParams read_params()
  {
    CostmapParams p;
    p.occupied_threshold =
      static_cast<int>(declare_parameter("occupied_threshold", static_cast<std::int64_t>(p.occupied_threshold)));
    p.inflation_radius = declare_parameter("inflation.radius", p.inflation_radius);
    p.inflation_decay = declare_parameter("inflation.decay", p.inflation_decay);
    p.prediction.k_sigma = declare_parameter("prediction.k_sigma", p.prediction.k_sigma);
    p.prediction.cost_start =
      static_cast<int>(declare_parameter("prediction.cost_start", static_cast<std::int64_t>(p.prediction.cost_start)));
    p.prediction.cost_end =
      static_cast<int>(declare_parameter("prediction.cost_end", static_cast<std::int64_t>(p.prediction.cost_end)));
    p.prediction.stationary_speed = declare_parameter("prediction.stationary_speed", p.prediction.stationary_speed);
    // The zone codes the robot may drive on (delivery_bot_core#65); keep them equal to the planner's zones.allowed.
    const std::vector<std::int64_t> allowed_default(p.zones_allowed.begin(), p.zones_allowed.end());
    p.zones_allowed.clear();
    for (const std::int64_t code : declare_parameter("zones.allowed", allowed_default)) {
      p.zones_allowed.push_back(static_cast<int>(std::clamp<std::int64_t>(code, -1, 101)));  // validate() rejects
    }
    // Soft band next to forbidden zones (delivery_bot_core#85); keep it equal to the planner's coarse.zones.clearance.*.
    p.zone_clearance.cost = static_cast<int>(std::clamp<std::int64_t>(
      declare_parameter("zones.clearance.cost", static_cast<std::int64_t>(p.zone_clearance.cost)), -1, 100));
    p.zone_clearance.full_distance = declare_parameter("zones.clearance.full_distance", p.zone_clearance.full_distance);
    p.zone_clearance.radius = declare_parameter("zones.clearance.radius", p.zone_clearance.radius);
    return p;
  }

  void on_map(const OccupancyGrid & message)  // NOLINT(readability-function-cognitive-complexity): log macros
  {
    std::string error;
    auto grid = from_message(message, error);
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!grid) {
      map_status_ = "/map rejected: " + error;
      RCLCPP_WARN(get_logger(), "%s", map_status_.c_str());
      return;
    }
    map_status_.clear();
    rebuild_static_locked(map_.emplace(std::move(*grid)));
  }

  /// /map/zones: the zone layer of the map (delivery_bot_core#65). Width 0: the map has none (any more).
  void on_zones(const OccupancyGrid & message)  // NOLINT(readability-function-cognitive-complexity): log macros
  {
    std::optional<Grid> grid;
    std::string error;
    if (message.info.width > 0 && message.info.height > 0) {
      grid = from_message(message, error);
      if (!grid) {
        RCLCPP_WARN(get_logger(), "/map/zones rejected: %s", error.c_str());
        return;
      }
    }
    const std::lock_guard<std::mutex> lock(mutex_);
    zones_ = std::move(grid);
    RCLCPP_INFO(
      get_logger(), "%s", zones_ ? "zone layer received" : "no zone layer: the static map alone sets the costs");
    if (map_) {
      rebuild_static_locked(*map_);
    }
  }

  /// The static layer from `map` (the newest /map) and /map/zones. The map server publishes the zone window right
  /// before the map window, but they may arrive in either order: while their geometries differ, the old costs stay.
  void rebuild_static_locked(const Grid & map)  // NOLINT(readability-function-cognitive-complexity): log macros
  {
    if (zones_ && !same_geometry(map, *zones_)) {
      if (zones_status_.empty()) {
        RCLCPP_INFO(get_logger(), "/map/zones and /map differ in geometry: waiting for the matching one");
      }
      zones_status_ = "waiting for /map/zones matching /map";
      return;
    }
    zones_status_.clear();
    const auto t0 = std::chrono::steady_clock::now();
    costmap_.set_static_map(map, zones_ ? &*zones_ : nullptr);
    // A new map may be the chunked map's window moving with the robot (delivery_bot_core#73): keep the obstacle layer
    // by re-applying the newest observation and tracks instead of publishing the static costs alone.
    if (observation_ || !tracks_.empty()) {
      costmap_.update(observation_ ? &*observation_ : nullptr, tracks_);
    }
    const std::chrono::duration<double, std::milli> ms = std::chrono::steady_clock::now() - t0;
    RCLCPP_INFO(
      get_logger(), "map %d x %d at %.3f m, origin (%.2f, %.2f)%s, costs in %.0f ms", map.width(), map.height(),
      map.resolution(), map.origin_x(), map.origin_y(), zones_ ? " with zones" : "", ms.count());
    publish_locked(now());
  }

  void on_occupancy(const OccupancyGrid & message)  // NOLINT(readability-function-cognitive-complexity)
  {
    if (message.header.frame_id != map_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "/occupancy/local must be in %s", map_frame_.c_str());
      return;
    }
    std::string error;
    auto grid = from_message(message, error);
    if (!grid) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "/occupancy/local rejected: %s", error.c_str());
      return;
    }
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      observation_ = std::move(grid);
      barrier_.occupancy(nanos(message.header.stamp));
    }
    changed_.notify_all();
  }

  void on_tracks(const TrackedObstacleArray & message)  // NOLINT(readability-function-cognitive-complexity)
  {
    if (!message.header.frame_id.empty() && message.header.frame_id != map_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "/tracked_obstacles must be in %s", map_frame_.c_str());
      return;
    }
    std::vector<Track> tracks;
    tracks.reserve(message.obstacles.size());
    for (const auto & obstacle : message.obstacles) {
      tracks.push_back(to_track(obstacle));
    }
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      tracks_ = std::move(tracks);
      barrier_.tracks(nanos(message.header.stamp));
    }
    changed_.notify_all();
  }

  void on_perception(const PointCloud2 & cloud)
  {
    const auto stamp = nanos(cloud.header.stamp);
    const std::lock_guard<std::mutex> lock(mutex_);
    if (last_perception_ && stamp < *last_perception_) {
      barrier_.reset();  // time went backwards (sim reset): the older stamps mean nothing now
    }
    last_perception_ = stamp;
    barrier_.perception(stamp);
  }

  void on_tf(const tf2_msgs::msg::TFMessage & message)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & t : message.transforms) {
      tf_.set(
        t.header.frame_id, t.child_frame_id,
        {t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)});
    }
  }

  void on_update_request(Trigger::Response & response)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!costmap_.has_map()) {
      fail_locked(response, "no /map");
      return;
    }
    std::string note;
    if (const auto barrier = barrier_.barrier()) {
      const auto timeout = std::chrono::duration<double>(update_timeout_);
      if (!changed_.wait_for(lock, timeout, [&] { return barrier_.ready(*barrier); })) {
        fail_locked(response, "timed out waiting for " + barrier_.missing(*barrier));
        return;
      }
    } else {
      note = " (no perception received yet)";
    }
    update_locked();
    response.success = true;
    response.message = update_status_ + note;
  }

  void periodic_update()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (costmap_.has_map()) {
      update_locked();
    }
  }

  // NOLINTNEXTLINE(readability-function-cognitive-complexity): log macros
  void fail_locked(Trigger::Response & response, const std::string & message)
  {
    update_failed_ = true;
    update_status_ = "last update failed: " + message;
    response.success = false;
    response.message = message;
    RCLCPP_WARN(get_logger(), "/costmap/update: %s", message.c_str());
  }

  void update_locked()
  {
    const auto t0 = std::chrono::steady_clock::now();
    costmap_.update(observation_ ? &*observation_ : nullptr, tracks_);
    const std::chrono::duration<double, std::milli> ms = std::chrono::steady_clock::now() - t0;
    update_failed_ = false;
    std::array<char, 64> text{};
    std::snprintf(text.data(), text.size(), "updated in %.1f ms", ms.count());
    update_status_ = text.data();
    publish_locked(now());
  }

  void publish_locked(const builtin_interfaces::msg::Time & stamp)
  {
    global_pub_->publish(to_message(costmap_.global(), map_frame_, stamp));
    const auto pose = tf_.lookup(map_frame_, base_frame_);
    have_pose_ = pose.has_value();
    if (pose) {
      local_pub_->publish(to_message(costmap_.local(pose->x, pose->y, local_size_), map_frame_, stamp));
    }
  }

  void publish_heartbeat()
  {
    Heartbeat message;
    message.header.stamp = now();
    message.node = get_name();
    message.status = Heartbeat::OK;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (!map_status_.empty()) {
        message.status = Heartbeat::WARN;
        message.detail = map_status_;
      } else if (!zones_status_.empty()) {
        message.status = Heartbeat::WARN;
        message.detail = zones_status_;
      } else if (!costmap_.has_map()) {
        // OK without a map: the stack also runs (in CI) before a map server publishes one.
        message.detail = "waiting for /map";
      } else if (update_failed_) {
        message.status = Heartbeat::WARN;
        message.detail = update_status_;
      } else if (!have_pose_) {
        // Not a fault: without localization (or before the first pose) only the global costmap is published.
        message.detail = "no " + map_frame_ + " -> " + base_frame_ + " transform: local costmap not published";
      } else {
        message.detail = update_status_;
      }
    }
    heartbeat_pub_->publish(message);
  }

  std::mutex mutex_;
  std::condition_variable changed_;
  Costmap2D costmap_;
  UpdateBarrier barrier_;
  std::optional<Grid> map_;    // the newest /map
  std::optional<Grid> zones_;  // the newest /map/zones, none without a zone layer
  std::optional<Grid> observation_;
  std::vector<Track> tracks_;
  PlanarTree tf_;
  std::optional<std::int64_t> last_perception_;
  std::string map_status_;
  std::string zones_status_;  // non-empty while /map/zones doesn't match /map
  std::string update_status_{"no update yet"};
  bool update_failed_{false};
  bool have_pose_{true};

  bool zones_enabled_{true};
  double local_size_{10.0};
  double update_timeout_{2.0};
  std::string map_frame_;
  std::string base_frame_;

  rclcpp::CallbackGroup::SharedPtr inputs_;
  rclcpp::CallbackGroup::SharedPtr updates_;
  rclcpp::CallbackGroup::SharedPtr heartbeats_;
  rclcpp::Subscription<OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<OccupancyGrid>::SharedPtr zones_sub_;  // null with zones.enabled false
  rclcpp::Subscription<OccupancyGrid>::SharedPtr occupancy_sub_;
  rclcpp::Subscription<TrackedObstacleArray>::SharedPtr tracks_sub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr points_sub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr stereo_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
  rclcpp::Publisher<OccupancyGrid>::SharedPtr global_pub_;
  rclcpp::Publisher<OccupancyGrid>::SharedPtr local_pub_;
  rclcpp::Publisher<Heartbeat>::SharedPtr heartbeat_pub_;
  rclcpp::Service<Trigger>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr update_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

}  // namespace delivery_bot_costmap

int main(int argc, char ** argv)
{
  try {
    rclcpp::init(argc, argv);
    // Three threads: inputs, updates (which may wait for inputs) and heartbeats run in parallel.
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    auto node = std::make_shared<delivery_bot_costmap::CostmapNode>();
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
  } catch (const std::exception & e) {
    std::fprintf(stderr, "costmap: %s\n", e.what());
    return 1;
  }
  return 0;
}
