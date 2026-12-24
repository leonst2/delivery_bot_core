#include "delivery_bot_planner/planner_node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "delivery_bot_collision/grid.hpp"
#include "delivery_bot_geometry/angle.hpp"
#include "delivery_bot_planner/coarse_route.hpp"
#include "delivery_bot_planner/path_metrics.hpp"
#include "delivery_bot_planner/replan.hpp"
#include "delivery_bot_planner/resample.hpp"
#include "delivery_bot_planner/start_escape.hpp"

namespace delivery_bot_planner
{

namespace dbg = delivery_bot_geometry;
namespace dbc = delivery_bot_collision;
using delivery_bot_interfaces::msg::Heartbeat;

namespace
{

constexpr double kPlanarYawTolerance = 1e-6;  // the map frame must not be rotated against the grid

dbg::Pose2 to_pose(const geometry_msgs::msg::Pose & pose)
{
  const auto & q = pose.orientation;
  return {pose.position.x, pose.position.y, PlanarTf::yaw_from_quaternion(q.x, q.y, q.z, q.w)};
}

}  // namespace

PlannerNode::PlannerNode(const rclcpp::NodeOptions & options)
: Node("planner", options)
{
  const std::string map_topic = declare_parameter("map_topic", std::string("/costmap/global"));
  // A chunked map's whole area at 0.25 m (delivery_bot_core#73); empty: no coarse map, routes stay in the window.
  const std::string coarse_topic = declare_parameter("coarse_map_topic", std::string("/map/coarse"));
  // Its zone layer (delivery_bot_core#65); empty: the coarse costs have no zones.
  const std::string coarse_zones_topic = declare_parameter("coarse_zones_topic", std::string("/map/zones/coarse"));
  // The zone window (delivery_bot_core#65), the costmap's geometry: a start on forbidden zone cells only is escaped.
  // Empty: every lethal cell at the start counts as an obstacle.
  const std::string zones_topic = declare_parameter("zones_topic", std::string("/map/zones"));
  map_frame_ = declare_parameter("map_frame", std::string("map"));
  base_frame_ = declare_parameter("base_frame", std::string("base_link"));
  default_time_limit_ = declare_parameter("default_time_limit", 1.0);
  path_resolution_ = declare_parameter("path_resolution", 0.05);
  // A start on forbidden zone cells may leave the zone cells within this band (m) of its footprint; keep it equal to
  // the executive's zones.escape_band.
  escape_band_ = std::max(0.0, declare_parameter("start_escape.band", escape_band_));
  const double heartbeat_period = declare_parameter("heartbeat_period", 0.25);

  footprint_params_.x_min = declare_parameter("footprint.x_min", footprint_params_.x_min);
  footprint_params_.x_max = declare_parameter("footprint.x_max", footprint_params_.x_max);
  footprint_params_.y_min = declare_parameter("footprint.y_min", footprint_params_.y_min);
  footprint_params_.y_max = declare_parameter("footprint.y_max", footprint_params_.y_max);
  footprint_params_.padding = declare_parameter("footprint.padding", footprint_params_.padding);
  checker_params_.rule.occupied_threshold =
    static_cast<int>(declare_parameter("occupied_threshold", static_cast<std::int64_t>(65)));
  checker_params_.rule.unknown =
    declare_parameter("unknown_is_lethal", true) ? dbc::UnknownPolicy::kLethal : dbc::UnknownPolicy::kFree;
  checker_params_.sweep_step = declare_parameter("sweep_step", checker_params_.sweep_step);

  PlannerParams & p = planner_params_;
  p.xy_resolution = declare_parameter("xy_resolution", p.xy_resolution);
  p.yaw_bins = static_cast<int>(declare_parameter("yaw_bins", static_cast<std::int64_t>(p.yaw_bins)));
  p.motion.wheelbase = declare_parameter("wheelbase", p.motion.wheelbase);
  p.motion.min_turning_radius = declare_parameter("min_turning_radius", p.motion.min_turning_radius);
  p.motion.arc_length = declare_parameter("primitive_length", p.motion.arc_length);
  p.motion.steering_count =
    static_cast<int>(declare_parameter("steering_count", static_cast<std::int64_t>(p.motion.steering_count)));
  p.motion.allow_reverse = declare_parameter("allow_reverse", p.motion.allow_reverse);
  p.reverse_penalty = declare_parameter("reverse_penalty", p.reverse_penalty);
  p.direction_change_penalty = declare_parameter("direction_change_penalty", p.direction_change_penalty);
  p.steering_penalty = declare_parameter("steering_penalty", p.steering_penalty);
  p.steering_change_penalty = declare_parameter("steering_change_penalty", p.steering_change_penalty);
  p.cost_weight = declare_parameter("cost_weight", p.cost_weight);
  p.heuristic_weight = declare_parameter("heuristic_weight", p.heuristic_weight);
  p.far_shot_max_cost = static_cast<int>(std::clamp<std::int64_t>(
    declare_parameter("far_shot_max_cost", static_cast<std::int64_t>(p.far_shot_max_cost)), 0, 101));  // validated
  p.goal_xy_tolerance = declare_parameter("goal_xy_tolerance", p.goal_xy_tolerance);
  p.goal_yaw_tolerance = declare_parameter("goal_yaw_tolerance", p.goal_yaw_tolerance);
  p.min_run_length = declare_parameter("min_run_length", p.min_run_length);
  reuse_params_.check_window = declare_parameter("reuse.check_window", reuse_params_.check_window);
  smooth_enabled_ = declare_parameter("smooth.enabled", smooth_enabled_);
  viz_ = declare_parameter("viz", viz_);
  smooth_params_.window =
    static_cast<std::size_t>(declare_parameter("smooth.window", static_cast<std::int64_t>(smooth_params_.window)));
  smooth_params_.passes =
    static_cast<int>(declare_parameter("smooth.passes", static_cast<std::int64_t>(smooth_params_.passes)));
  // The coarse map's costs, as the costmap computes them for /map: keep these equal to the costmap's parameters.
  coarse_params_.occupied_threshold = static_cast<int>(
    declare_parameter("coarse.occupied_threshold", static_cast<std::int64_t>(coarse_params_.occupied_threshold)));
  coarse_params_.inflation_radius = declare_parameter("coarse.inflation.radius", coarse_params_.inflation_radius);
  coarse_params_.inflation_decay = declare_parameter("coarse.inflation.decay", coarse_params_.inflation_decay);
  // The zone codes the robot may drive on: keep them equal to the costmap's zones.allowed.
  const std::vector<std::int64_t> allowed_default(
    coarse_params_.zones_allowed.begin(), coarse_params_.zones_allowed.end());
  coarse_params_.zones_allowed.clear();
  for (const std::int64_t code : declare_parameter("zones.allowed", allowed_default)) {
    coarse_params_.zones_allowed.push_back(static_cast<int>(std::clamp<std::int64_t>(code, -1, 101)));  // validated
  }
  // The zone clearance band (delivery_bot_core#85): keep it equal to the costmap's zones.clearance.*.
  coarse_params_.zone_clearance.cost = static_cast<int>(std::clamp<std::int64_t>(
    declare_parameter("coarse.zones.clearance.cost", static_cast<std::int64_t>(coarse_params_.zone_clearance.cost)), -1,
    100));  // validated
  coarse_params_.zone_clearance.full_distance =
    declare_parameter("coarse.zones.clearance.full_distance", coarse_params_.zone_clearance.full_distance);
  coarse_params_.zone_clearance.radius =
    declare_parameter("coarse.zones.clearance.radius", coarse_params_.zone_clearance.radius);
  coarse_params_.validate();
  // Goals outside the window: a 2D route on the coarse map, Hybrid A* only in the window (delivery_bot_core#65).
  route_params_.enabled = declare_parameter("route_guide.enabled", route_params_.enabled);
  route_params_.window_margin = declare_parameter("route_guide.window_margin", route_params_.window_margin);
  route_params_.min_kinematic_ahead =
    declare_parameter("route_guide.min_kinematic_ahead", route_params_.min_kinematic_ahead);
  route_params_.max_reroutes = static_cast<int>(std::max<std::int64_t>(
    declare_parameter("route_guide.max_reroutes", static_cast<std::int64_t>(route_params_.max_reroutes)), 0));
  route_params_.block_radius = std::max(declare_parameter("route_guide.block_radius", route_params_.block_radius), 0.0);
  route_params_.max_blocked = static_cast<int>(std::max<std::int64_t>(
    declare_parameter("route_guide.max_blocked", static_cast<std::int64_t>(route_params_.max_blocked)), 0));
  route_params_.min_subgoal_distance = reuse_params_.check_window;
  // A kept route's check window and its join (up to join_ahead.back()) must lie on the kinematic part.
  const double kinematic_floor = reuse_params_.check_window + reuse_params_.join_ahead.back();
  if (route_params_.min_kinematic_ahead < kinematic_floor) {
    RCLCPP_WARN(
      get_logger(), "route_guide.min_kinematic_ahead %.1f m raised to %.1f m (reuse.check_window + the join)",
      route_params_.min_kinematic_ahead, kinematic_floor);
    route_params_.min_kinematic_ahead = kinematic_floor;
  }

  const auto latched = rclcpp::QoS(1).transient_local().reliable();
  map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic, latched, [this](const nav_msgs::msg::OccupancyGrid & map) { on_map(map); });
  if (!coarse_topic.empty()) {
    coarse_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      coarse_topic, latched, [this](const nav_msgs::msg::OccupancyGrid & map) { on_coarse_map(map); });
  }
  if (!coarse_topic.empty() && !coarse_zones_topic.empty()) {
    coarse_zones_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      coarse_zones_topic, latched, [this](const nav_msgs::msg::OccupancyGrid & zones) { on_coarse_zones(zones); });
  }
  if (!zones_topic.empty()) {
    zones_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      zones_topic, latched, [this](const nav_msgs::msg::OccupancyGrid & zones) { on_zones(zones); });
  }
  tf_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", rclcpp::QoS(100), [this](const tf2_msgs::msg::TFMessage & message) { on_tf(message); });
  tf_static_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf_static", rclcpp::QoS(100).transient_local(),
    [this](const tf2_msgs::msg::TFMessage & message) { on_tf(message); });
  plan_publisher_ = create_publisher<nav_msgs::msg::Path>("/plan", latched);
  if (viz_) {
    tree_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>("/viz/planner/search_tree", latched);
  }
  heartbeat_publisher_ = create_publisher<Heartbeat>("/heartbeat", 10);
  // A wall timer runs on the steady clock: with use_sim_time, ROS timers stop without /clock.
  heartbeat_timer_ =
    create_wall_timer(std::chrono::duration<double>(heartbeat_period), [this] { publish_heartbeat(); });

  action_server_ = rclcpp_action::create_server<PlanPath>(
    this, "/plan_path",
    [](const rclcpp_action::GoalUUID &, const std::shared_ptr<const PlanPath::Goal> &) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<GoalHandle> &) { return rclcpp_action::CancelResponse::ACCEPT; },
    [this](const std::shared_ptr<GoalHandle> & goal_handle) {
      // Searches take up to the time limit: off the executor thread, so heartbeats and maps keep flowing.
      std::thread([this, goal_handle] { execute(goal_handle); }).detach();
    });
}

void PlannerNode::on_map(const nav_msgs::msg::OccupancyGrid & map)
{
  const auto & info = map.info;
  const double yaw = to_pose(info.origin).yaw;
  const std::lock_guard<std::mutex> lock(state_mutex_);
  if (std::abs(yaw) > kPlanarYawTolerance) {
    map_status_ = "map rejected: origin yaw must be 0";
    map_problem_ = true;
    RCLCPP_WARN(get_logger(), "%s", map_status_.c_str());
    return;
  }
  try {
    dbc::Grid grid(
      static_cast<int>(info.width), static_cast<int>(info.height), info.resolution, info.origin.position.x,
      info.origin.position.y, std::vector<std::int8_t>(map.data.begin(), map.data.end()));
    auto checker =
      std::make_shared<const dbc::CollisionChecker>(std::move(grid), footprint_params_.make(), checker_params_);
    planner_ = std::make_shared<HybridAStar>(checker, planner_params_);
    // last_path_ stays: the costmap republishes on every update, and the next request checks the route against it.
    map_problem_ = false;
    map_status_ = "map " + std::to_string(info.width) + " x " + std::to_string(info.height) + " at " +
                  std::to_string(info.resolution) + " m";
    RCLCPP_INFO(get_logger(), "%s", map_status_.c_str());
  } catch (const std::exception & e) {
    map_status_ = std::string("map rejected: ") + e.what();
    map_problem_ = true;
    RCLCPP_WARN(get_logger(), "%s", map_status_.c_str());
  }
}

namespace
{

/// The grid of a coarse map or zone message; nullopt for a rotated one. Throws std::invalid_argument if malformed.
std::optional<dbc::Grid> to_grid(const nav_msgs::msg::OccupancyGrid & message)
{
  const auto & info = message.info;
  if (std::abs(to_pose(info.origin).yaw) > kPlanarYawTolerance) {
    return std::nullopt;
  }
  return dbc::Grid(
    static_cast<int>(info.width), static_cast<int>(info.height), info.resolution, info.origin.position.x,
    info.origin.position.y, std::vector<std::int8_t>(message.data.begin(), message.data.end()));
}

}  // namespace

void PlannerNode::on_coarse_map(const nav_msgs::msg::OccupancyGrid & map)
{
  const auto & info = map.info;
  if (info.width == 0 || info.height == 0) {
    coarse_map_.reset();
    const std::lock_guard<std::mutex> lock(state_mutex_);
    coarse_.reset();        // a single map was loaded: no coarse map any more
    route_blocks_.clear();  // the disks belong to the coarse map they were found on
    RCLCPP_INFO(get_logger(), "no coarse map: routes are searched on %s only", map_subscription_->get_topic_name());
    return;
  }
  try {
    auto grid = to_grid(map);
    if (!grid) {
      RCLCPP_WARN(get_logger(), "coarse map rejected: origin yaw must be 0");
      return;
    }
    update_coarse_costs(coarse_map_.emplace(std::move(*grid)));
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "coarse map rejected: %s", e.what());
  }
}

void PlannerNode::on_coarse_zones(const nav_msgs::msg::OccupancyGrid & zones)
{
  try {
    std::optional<dbc::Grid> grid;
    if (zones.info.width > 0 && zones.info.height > 0) {
      grid = to_grid(zones);
      if (!grid) {
        RCLCPP_WARN(get_logger(), "coarse zones rejected: origin yaw must be 0");
        return;
      }
    }
    coarse_zones_ = std::move(grid);  // none: the map has no zone layer (any more)
    if (coarse_map_) {
      update_coarse_costs(*coarse_map_);
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "coarse zones rejected: %s", e.what());
  }
}

void PlannerNode::on_zones(const nav_msgs::msg::OccupancyGrid & zones)
{
  std::shared_ptr<const dbc::Grid> grid;
  try {
    if (zones.info.width > 0 && zones.info.height > 0) {
      auto parsed = to_grid(zones);
      if (!parsed) {
        RCLCPP_WARN(get_logger(), "zones rejected: origin yaw must be 0");
        return;
      }
      grid = std::make_shared<const dbc::Grid>(std::move(*parsed));
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "zones rejected: %s", e.what());
    return;
  }
  const std::lock_guard<std::mutex> lock(state_mutex_);
  zones_ = std::move(grid);  // null: the map has no zone layer (any more)
}

void PlannerNode::update_coarse_costs(const dbc::Grid & map)
{
  // The map server publishes the coarse zones and the coarse map together, but they may arrive in either order:
  // while their geometries differ, the previous costs stay.
  const dbc::Grid * zones = coarse_zones_ ? &*coarse_zones_ : nullptr;
  if (zones != nullptr && !delivery_bot_costmap::same_geometry(map, *zones)) {
    RCLCPP_INFO(get_logger(), "coarse zones and coarse map differ in geometry: waiting for the matching one");
    return;
  }
  const auto t0 = std::chrono::steady_clock::now();
  dbc::Grid costs = coarse_costs(map, coarse_params_, zones);
  const std::chrono::duration<double, std::milli> ms = std::chrono::steady_clock::now() - t0;
  // Its distance field once here: on a large map it takes too long for a plan (see coarse_route.hpp).
  const dbc::Footprint footprint = footprint_params_.make();
  const double cap = coarse_distance_cap(footprint, checker_params_, map.resolution());
  auto checker =
    std::make_shared<const dbc::CollisionChecker>(coarse_checker(std::move(costs), footprint, checker_params_, cap));
  const std::chrono::duration<double, std::milli> total = std::chrono::steady_clock::now() - t0;
  {
    const std::lock_guard<std::mutex> lock(state_mutex_);
    coarse_ = std::move(checker);
    route_blocks_.clear();  // the disks belong to the coarse map they were found on
  }
  RCLCPP_INFO(
    get_logger(), "coarse map %d x %d at %.3f m%s, costs in %.0f ms, checker in %.0f ms", map.width(), map.height(),
    map.resolution(), zones != nullptr ? " with zones" : "", ms.count(), (total - ms).count());
}

std::vector<BlockedDisk> PlannerNode::blocked_disks()
{
  const std::lock_guard<std::mutex> lock(state_mutex_);
  return route_blocks_.disks();
}

void PlannerNode::on_tf(const tf2_msgs::msg::TFMessage & message)
{
  const std::lock_guard<std::mutex> lock(state_mutex_);
  for (const auto & t : message.transforms) {
    const auto & q = t.transform.rotation;
    tf_.set(
      t.header.frame_id, t.child_frame_id,
      {t.transform.translation.x, t.transform.translation.y, PlanarTf::yaw_from_quaternion(q.x, q.y, q.z, q.w)});
  }
}

void PlannerNode::publish_heartbeat()
{
  Heartbeat message;
  message.header.stamp = now();
  message.node = get_name();
  {
    const std::lock_guard<std::mutex> lock(state_mutex_);
    // OK without a map: the stack also runs (in CI) before a map server or costmap publishes one.
    message.status = map_problem_ ? Heartbeat::WARN : Heartbeat::OK;
    message.detail = map_status_;
  }
  heartbeat_publisher_->publish(message);
}

nav_msgs::msg::Path PlannerNode::to_message(const dbg::Path & path, const std::vector<dbg::Pose2> & route) const
{
  nav_msgs::msg::Path message;
  message.header.frame_id = map_frame_;
  message.header.stamp = now();
  const auto add = [&message](const dbg::Pose2 & p) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = message.header;
    pose.pose.position.x = p.x;
    pose.pose.position.y = p.y;
    pose.pose.orientation.z = std::sin(p.yaw / 2.0);
    pose.pose.orientation.w = std::cos(p.yaw / 2.0);
    message.poses.push_back(pose);
  };
  for (const dbg::PathSample & sample : resample(path, path_resolution_)) {
    add(sample.pose);
  }
  if (route.empty()) {
    return message;
  }
  // The route guide has no kinematics (its poses follow the 2D route, their yaw is the route direction over 2 m), so no
  // step may run from the kinematic part into it: the repeated pose ends the kinematic part's last run, as at a cusp
  // (delivery_bot_core#84). After a path that ends reversing it is the cusp too.
  dbg::Pose2 from = path.end();
  if (!path.empty()) {
    add(from);
  }
  for (const dbg::Pose2 & to : route) {
    const double d = std::hypot(to.x - from.x, to.y - from.y);
    const auto n = static_cast<int>(std::max(1.0, std::ceil(d / path_resolution_ - 1e-9)));
    for (int k = 1; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      add(
        {from.x + t * (to.x - from.x), from.y + t * (to.y - from.y),
         dbg::normalize_angle(from.yaw + t * dbg::angle_diff(to.yaw, from.yaw))});
    }
    from = to;
  }
  return message;
}

namespace
{

/// Length of the route guide after a path that ends at `from`.
double route_length(const dbg::Pose2 & from, const std::vector<dbg::Pose2> & route)
{
  double length = 0.0;
  dbg::Pose2 previous = from;
  for (const dbg::Pose2 & p : route) {
    length += std::hypot(p.x - previous.x, p.y - previous.y);
    previous = p;
  }
  return length;
}

}  // namespace

void PlannerNode::publish_tree(const PlanResult & planned, const dbg::Pose2 & start, const dbg::Pose2 & goal) const
{
  if (!tree_publisher_ || planned.expanded == 0) {
    return;  // viz off, or a reused path (no search)
  }
  using visualization_msgs::msg::Marker;
  std_msgs::msg::Header header;
  header.frame_id = map_frame_;
  header.stamp = now();
  visualization_msgs::msg::MarkerArray markers;
  Marker clear;
  clear.header = header;
  clear.action = Marker::DELETEALL;
  markers.markers.push_back(clear);

  constexpr double kZ = 0.03;  // just above the map
  Marker tree;
  tree.header = header;
  tree.ns = "search_tree";
  tree.id = 0;
  tree.type = Marker::LINE_LIST;
  tree.action = Marker::ADD;
  tree.pose.orientation.w = 1.0;
  tree.scale.x = 0.01;
  tree.color.a = 1.0;
  std_msgs::msg::ColorRGBA forward;
  forward.r = 0.3F;
  forward.g = 0.6F;
  forward.b = 1.0F;
  forward.a = 0.6F;
  std_msgs::msg::ColorRGBA reverse;
  reverse.r = 1.0F;
  reverse.g = 0.5F;
  reverse.b = 0.1F;
  reverse.a = 0.6F;
  tree.points.reserve(2 * planned.tree.size());
  tree.colors.reserve(2 * planned.tree.size());
  for (const SearchEdge & edge : planned.tree) {
    for (const dbg::Pose2 & pose : {edge.from, edge.to}) {
      geometry_msgs::msg::Point point;
      point.x = pose.x;
      point.y = pose.y;
      point.z = kZ;
      tree.points.push_back(point);
      tree.colors.push_back(edge.direction < 0 ? reverse : forward);
    }
  }
  if (!tree.points.empty()) {
    markers.markers.push_back(tree);
  }

  int id = 1;
  for (const dbg::Pose2 & pose : {start, goal}) {
    Marker arrow;
    arrow.header = header;
    arrow.ns = "search_ends";
    arrow.id = id++;
    arrow.type = Marker::ARROW;
    arrow.action = Marker::ADD;
    arrow.pose.position.x = pose.x;
    arrow.pose.position.y = pose.y;
    arrow.pose.position.z = kZ;
    arrow.pose.orientation.z = std::sin(pose.yaw / 2.0);
    arrow.pose.orientation.w = std::cos(pose.yaw / 2.0);
    arrow.scale.x = 0.6;
    arrow.scale.y = 0.08;
    arrow.scale.z = 0.08;
    arrow.color.g = 1.0F;
    arrow.color.r = id == 2 ? 0.2F : 1.0F;
    arrow.color.a = 1.0F;
    markers.markers.push_back(arrow);
  }
  tree_publisher_->publish(markers);
}

PlannerNode::Snapshot PlannerNode::snapshot(const PlanPath::Goal & goal)
{
  const std::lock_guard<std::mutex> lock(state_mutex_);
  Snapshot snap;
  snap.planner = planner_;
  snap.coarse = coarse_;
  snap.zones = zones_;
  snap.previous_path = last_path_;
  snap.previous_route = last_route_;
  snap.previous_goal = last_goal_;
  if (goal.start.header.frame_id.empty()) {
    snap.start = tf_.lookup(map_frame_, base_frame_);
  } else if (goal.start.header.frame_id == map_frame_) {
    snap.start = to_pose(goal.start.pose);
  }
  return snap;
}

std::uint8_t PlannerNode::check_request(const Snapshot & snap, const PlanPath::Goal & goal) const
{
  if (!snap.planner) {
    RCLCPP_WARN(get_logger(), "PlanPath: no map received yet");
    return PlanPath::Result::ERROR_NO_PATH;
  }
  if (!snap.start) {
    RCLCPP_WARN(
      get_logger(), "PlanPath: no start (an empty frame_id needs TF %s -> %s)", map_frame_.c_str(),
      base_frame_.c_str());
    return PlanPath::Result::ERROR_INVALID_START;
  }
  if (goal.goal.header.frame_id != map_frame_) {
    RCLCPP_WARN(get_logger(), "PlanPath: the goal must be in frame %s", map_frame_.c_str());
    return PlanPath::Result::ERROR_INVALID_GOAL;
  }
  return PlanPath::Result::ERROR_NONE;
}

bool PlannerNode::escape_start(Snapshot & snap) const
{
  if (!snap.start) {
    return false;  // check_request has reported it
  }
  const dbg::Pose2 start = *snap.start;
  const dbc::CollisionChecker & checker = snap.planner->checker();
  if (!checker.in_collision(start)) {
    return true;
  }
  const StartContact contact = classify_start(checker, start, snap.zones.get(), coarse_params_.zones_allowed);
  const std::string what = describe(contact, checker.grid(), snap.zones.get());
  const double yaw = start.yaw * 180.0 / dbg::kPi;
  if (!contact.escapable()) {
    RCLCPP_WARN(
      get_logger(), "PlanPath: invalid start (%.3f, %.3f, %.1f deg): the footprint overlaps %s", start.x, start.y, yaw,
      what.c_str());
    return false;
  }
  // The robot stands (with its padding) on forbidden zone cells, e.g. a few cm over a border after a step along it:
  // this search may leave them. Paths still can't cross any other zone cell.
  RCLCPP_INFO(
    get_logger(), "PlanPath: start (%.3f, %.3f, %.1f deg) on %s: start escape, the zone cells within %.2f m exempt",
    start.x, start.y, yaw, what.c_str(), escape_band_);
  const std::vector<dbc::CellIndex> exempt =
    escape_cells(checker, start, snap.zones.get(), coarse_params_.zones_allowed, escape_band_);
  snap.planner = std::make_shared<HybridAStar>(exempt_cells(checker, exempt), snap.planner->params());
  return true;
}

PlanResult PlannerNode::search(
  const Snapshot & snap, const dbg::Pose2 & target, const std::shared_ptr<GoalHandle> & goal_handle,
  std::chrono::steady_clock::time_point started, std::string & replan_reason, std::shared_ptr<const HybridAStar> & used,
  std::vector<dbg::Pose2> & route, BlockUpdate & blocks) const
{
  used = snap.planner;
  route.clear();
  blocks = {};
  const dbg::Pose2 start = snap.start.value_or(dbg::Pose2{});
  // Fast path: the route to the same goal still fits close ahead (delivery_bot_core#67).
  ReuseResult reuse =
    snap.previous_path
      ? reuse_previous(*snap.planner, *snap.previous_path, snap.previous_goal, start, target, reuse_params_)
      : ReuseResult{std::nullopt, "first plan"};
  if (reuse.path && !snap.previous_route.empty() && reuse.path->length() < route_params_.min_kinematic_ahead) {
    // Only the path up to the subgoal is kinematic: search again before the robot gets near the route guide.
    std::array<char, 64> text{};
    std::snprintf(text.data(), text.size(), "route guide ahead (%.1f m kinematic)", reuse.path->length());
    reuse = {std::nullopt, text.data()};
  }
  if (reuse.path) {
    route = snap.previous_route;
    replan_reason.clear();
    PlanResult result;
    result.error = PlanError::kNone;
    result.cost = snap.planner->path_cost(*reuse.path);
    result.path = std::move(*reuse.path);
    return result;
  }
  replan_reason = reuse.reason;
  const auto goal = goal_handle->get_goal();
  const double time_limit = goal->time_limit > 0.0F ? goal->time_limit : default_time_limit_;
  PlanLimits limits;
  limits.deadline = started + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                std::chrono::duration<double>(time_limit));
  limits.cancelled = [&goal_handle] { return goal_handle->is_canceling(); };
  limits.record_tree = viz_;
  limits.progress = [&goal_handle](std::size_t expanded) {
    auto feedback = std::make_shared<PlanPath::Feedback>();
    feedback->expanded_nodes = static_cast<std::uint32_t>(expanded);
    goal_handle->publish_feedback(feedback);
  };
  // A goal in the fine window is searched there; one outside it (or a route that has to leave the window) on the
  // coarse map with the fine window laid over it (delivery_bot_core#73).
  const dbc::Grid & fine = snap.planner->checker().grid();
  std::optional<PlanResult> in_window;
  if (!snap.coarse || fine.contains_world(target.x, target.y)) {
    in_window = snap.planner->plan(start, target, limits);
    if (!snap.coarse || in_window->error != PlanError::kNoPath) {
      return std::move(*in_window);
    }
  }
  if (!nests(snap.coarse->grid(), fine)) {
    RCLCPP_WARN(
      get_logger(), "PlanPath: the costmap window doesn't nest in the coarse map; searching the coarse map alone");
  }
  const auto t0 = std::chrono::steady_clock::now();
  const double cap =
    coarse_distance_cap(snap.coarse->footprint(), snap.coarse->params(), snap.coarse->grid().resolution());
  if (!route_params_.enabled) {
    auto checker = std::make_shared<const dbc::CollisionChecker>(overlay_checker(*snap.coarse, fine, cap));
    auto coarse = std::make_shared<HybridAStar>(checker, planner_params_);
    used = coarse;
    RCLCPP_INFO(
      get_logger(), "PlanPath: searching the coarse map (the goal is outside the %d x %d window)", fine.width(),
      fine.height());
    return coarse->plan(start, target, limits);
  }
  // The coarse map gives only a 2D route; Hybrid A* runs in the window, to a subgoal on that route. The route map
  // holds only the cells the window changes, and the route search reuses its workspace (one search at a time).
  const RouteMap route_map(*snap.coarse, fine, cap);
  const double overlay_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  GuidedPlan guided =
    plan_guided(*snap.planner, route_map, start, target, route_params_, limits, snap.blocked, &route_workspace_);
  if (guided.route_in_window && in_window) {
    return std::move(*in_window);  // the route never leaves the window, where the search found no path
  }
  // Every disk comes from searches that ended in kNoPath, also if a later reroute timed out.
  blocks.added = std::move(guided.blocked);
  blocks.drop_kept = guided.dropped_kept;
  if (guided.dropped_kept) {
    RCLCPP_INFO(
      get_logger(), "PlanPath: the %zu disk(s) kept for this goal closed every route: dropped", snap.blocked.size());
  }
  if (!blocks.added.empty()) {
    RCLCPP_INFO(
      get_logger(), "PlanPath: route guide rerouted %zu time(s) around an undrivable passage (%zu disk(s) added)",
      guided.reroutes, blocks.added.size());
  }
  if (guided.kinematic.error == PlanError::kNone) {
    RCLCPP_INFO(
      get_logger(),
      "PlanPath: route guide on the coarse map (overlay %.0f ms): subgoal (%.2f, %.2f, %.0f deg) in the %d x %d "
      "window after %zu fine search(es) (%zu expansions in all), %.1f m route guide to the goal",
      overlay_ms, guided.subgoal.x, guided.subgoal.y, guided.subgoal.yaw * 180.0 / dbg::kPi, fine.width(),
      fine.height(), guided.attempts, guided.kinematic.expanded,
      route_length(guided.kinematic.path.end(), guided.route));
  } else {
    RCLCPP_INFO(
      get_logger(),
      "PlanPath: route guide on the coarse map (overlay %.0f ms): no path (%zu fine search(es), error %d) after %.0f "
      "ms",
      overlay_ms, guided.attempts, static_cast<int>(guided.kinematic.error),
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count());
  }
  route = std::move(guided.route);
  return std::move(guided.kinematic);
}

void PlannerNode::execute(const std::shared_ptr<GoalHandle> & goal_handle)
{
  const std::lock_guard<std::mutex> plan_lock(plan_mutex_);
  const auto started = std::chrono::steady_clock::now();
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<PlanPath::Result>();
  const auto finish = [&](std::uint8_t error) {
    result->error_code = error;
    result->planning_time =
      static_cast<float>(std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
    if (error == PlanPath::Result::ERROR_NONE) {
      goal_handle->succeed(result);
    } else {
      goal_handle->abort(result);
    }
  };

  Snapshot snap = snapshot(*goal);
  if (const std::uint8_t error = check_request(snap, *goal); error != PlanPath::Result::ERROR_NONE) {
    finish(error);
    return;
  }
  if (!escape_start(snap)) {
    finish(PlanPath::Result::ERROR_INVALID_START);
    return;
  }
  const dbg::Pose2 target = to_pose(goal->goal.pose);
  {
    // Only an accepted request to another goal clears the disks.
    const std::lock_guard<std::mutex> lock(state_mutex_);
    snap.blocked = route_blocks_.for_goal(target);
    snap.blocks_generation = route_blocks_.generation();
  }
  std::string replan_reason;
  std::shared_ptr<const HybridAStar> used;
  std::vector<dbg::Pose2> route;
  BlockUpdate blocks;
  const PlanResult planned = search(snap, target, goal_handle, started, replan_reason, used, route, blocks);
  if (!blocks.added.empty() || blocks.drop_kept) {
    const std::lock_guard<std::mutex> lock(state_mutex_);
    if (route_blocks_.generation() == snap.blocks_generation) {  // else found on a coarse map replaced meanwhile
      if (blocks.drop_kept) {
        route_blocks_.clear();
      }
      route_blocks_.add(target, blocks.added, static_cast<std::size_t>(route_params_.max_blocked));
    }
  }
  const bool reused = replan_reason.empty();
  result->reused = reused;
  result->replan_reason = replan_reason;
  if (!reused) {
    RCLCPP_INFO(get_logger(), "PlanPath: full search (%s)", replan_reason.c_str());
  }
  publish_tree(planned, snap.start.value_or(dbg::Pose2{}), target);
  if (planned.error == PlanError::kCancelled) {
    result->error_code = PlanPath::Result::ERROR_NO_PATH;
    goal_handle->canceled(result);
    return;
  }
  if (planned.error != PlanError::kNone) {
    finish(static_cast<std::uint8_t>(planned.error));
    return;
  }
  dbg::Path path = post_process(*used, planned, reused, *result);
  if (!route.empty()) {
    // The whole route on /plan; the metrics but the length describe the kinematic part.
    result->path = to_message(path, route);
    result->length += static_cast<float>(route_length(path.end(), route));
  }
  plan_publisher_->publish(result->path);
  {
    // Kept even if the map changed meanwhile: the next request checks it against the newest map.
    const std::lock_guard<std::mutex> lock(state_mutex_);
    last_path_ = std::move(path);
    last_route_ = std::move(route);
    last_goal_ = target;
  }
  finish(PlanPath::Result::ERROR_NONE);
}

dbg::Path PlannerNode::post_process(
  const HybridAStar & planner, const PlanResult & planned, bool reused, PlanPath::Result & result) const
{
  const auto started = std::chrono::steady_clock::now();
  dbg::Path path = planned.path;
  // A reused route was smoothed when it was searched; smoothing it again would move it a little on every request.
  if (smooth_enabled_ && !reused) {
    dbg::Path smoothed = smooth(planner, planned.path, smooth_params_);
    if (validate(
          planner.checker(), smoothed, planner.params().motion.min_turning_radius, planner.params().min_run_length)) {
      path = std::move(smoothed);
    } else {
      // The smoother only accepts checked shortcuts, so this means a bug: keep the searched path.
      RCLCPP_WARN(get_logger(), "PlanPath: the smoothed path failed validation; using the unsmoothed one");
    }
  }
  const double smoothing_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  const PathMetrics metrics = measure(planner.checker(), path, path_resolution_);
  const double shortest = shortest_run(path);
  if (has_short_run(path.segments(), planner.params().min_run_length, true)) {
    // The search and the smoother both avoid short runs (#43), so this is a bug; the executive's progress check still
    // ends a goal whose steps don't move.
    RCLCPP_WARN(
      get_logger(), "PlanPath: the path has a %.3f m run (min_run_length %.2f m)", shortest,
      planner.params().min_run_length);
  }
  const double cost = planner.path_cost(path);
  result.path = to_message(path, {});
  result.cost = static_cast<float>(cost);
  result.length = static_cast<float>(metrics.length);
  result.max_curvature = static_cast<float>(metrics.max_curvature);
  result.min_clearance = static_cast<float>(metrics.min_clearance);
  const std::string source =
    planned.expanded > 0 ? std::to_string(planned.expanded) + " expansions" : std::string("previous path reused");
  RCLCPP_INFO(
    get_logger(),
    "PlanPath: %.2f m, %zu cusps, shortest run %.2f m, max curvature %.3f 1/m, min clearance %.3f m, cost %.2f "
    "(unsmoothed %.2f), %s, smoothing %.1f ms",
    metrics.length, metrics.cusps, std::isinf(shortest) ? 0.0 : shortest, metrics.max_curvature, metrics.min_clearance,
    cost, planned.cost, source.c_str(), 1e3 * smoothing_time);
  return path;
}

}  // namespace delivery_bot_planner
