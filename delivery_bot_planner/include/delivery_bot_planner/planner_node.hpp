// The planner node (delivery_bot_core#17): PlanPath action server around the Hybrid-A* search.

#ifndef DELIVERY_BOT_PLANNER_PLANNER_NODE_HPP_
#define DELIVERY_BOT_PLANNER_PLANNER_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <delivery_bot_interfaces/action/plan_path.hpp>
#include <delivery_bot_interfaces/msg/heartbeat.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_collision/footprint.hpp"
#include "delivery_bot_collision/grid.hpp"
#include "delivery_bot_costmap/costmap2d.hpp"
#include "delivery_bot_geometry/path.hpp"
#include "delivery_bot_geometry/se2.hpp"
#include "delivery_bot_planner/hybrid_astar.hpp"
#include "delivery_bot_planner/planar_tf.hpp"
#include "delivery_bot_planner/planner_params.hpp"
#include "delivery_bot_planner/replan.hpp"
#include "delivery_bot_planner/route_guide.hpp"
#include "delivery_bot_planner/smoothing.hpp"

namespace delivery_bot_planner
{

class PlannerNode : public rclcpp::Node
{
public:
  using PlanPath = delivery_bot_interfaces::action::PlanPath;
  using GoalHandle = rclcpp_action::ServerGoalHandle<PlanPath>;

  explicit PlannerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// The route guide's blocked disks kept for the current goal (delivery_bot_core#77), for tests and diagnostics.
  [[nodiscard]] std::vector<BlockedDisk> blocked_disks();

private:
  void on_map(const nav_msgs::msg::OccupancyGrid & map);
  /// /map/coarse (delivery_bot_core#73): its costs, for routes to goals outside the costmap window.
  void on_coarse_map(const nav_msgs::msg::OccupancyGrid & map);
  /// /map/zones/coarse (delivery_bot_core#65): the coarse map's zone layer; forbidden zones are lethal in its costs.
  void on_coarse_zones(const nav_msgs::msg::OccupancyGrid & zones);
  /// /map/zones (delivery_bot_core#65): the zone window, the costmap's geometry; tells zone cells from obstacles at
  /// the start.
  void on_zones(const nav_msgs::msg::OccupancyGrid & zones);
  /// Recomputes coarse_ from `map` (the newest coarse map) and coarse_zones_, if their geometries match.
  void update_coarse_costs(const delivery_bot_collision::Grid & map);
  void on_tf(const tf2_msgs::msg::TFMessage & message);
  void publish_heartbeat();
  // What a request needs from the shared state, copied under the lock.
  struct Snapshot
  {
    std::shared_ptr<HybridAStar> planner;
    std::shared_ptr<const delivery_bot_collision::CollisionChecker> coarse;  // on the coarse costs, or null
    std::shared_ptr<const delivery_bot_collision::Grid> zones;               // the zone window, or null
    std::optional<delivery_bot_geometry::Pose2> start;
    std::optional<delivery_bot_geometry::Path> previous_path;
    std::vector<delivery_bot_geometry::Pose2> previous_route;  // the route guide after previous_path, if any
    delivery_bot_geometry::Pose2 previous_goal;
    std::vector<BlockedDisk> blocked;    // the route guide's blocked disks for this goal (delivery_bot_core#77) ...
    std::uint64_t blocks_generation{0};  // ... and their generation (a new coarse map counts it on)
  };
  // What a search changes in the kept disks: these added, the kept ones dropped first if they closed every route.
  struct BlockUpdate
  {
    std::vector<BlockedDisk> added;
    bool drop_kept{false};
  };

  [[nodiscard]] Snapshot snapshot(const PlanPath::Goal & goal);
  [[nodiscard]] std::uint8_t check_request(const Snapshot & snap, const PlanPath::Goal & goal) const;
  /// A start on forbidden zone cells only (see start_escape.hpp) gets a planner with those cells exempt; false (and
  /// a log line naming the cells) for a start on any other obstacle.
  [[nodiscard]] bool escape_start(Snapshot & snap) const;
  /// The reused previous path (`replan_reason` empty) or a fresh search (`replan_reason` says why). `used` is the
  /// planner whose map the result was found on: the fine window's, or the coarse map's. `route` is the route guide
  /// after the (kinematic) result to a goal outside the window, empty if the result reaches the goal. `blocks` says how
  /// the route guide changed the disks kept for the goal.
  [[nodiscard]] PlanResult search(
    const Snapshot & snap, const delivery_bot_geometry::Pose2 & target, const std::shared_ptr<GoalHandle> & goal_handle,
    std::chrono::steady_clock::time_point started, std::string & replan_reason,
    std::shared_ptr<const HybridAStar> & used, std::vector<delivery_bot_geometry::Pose2> & route,
    BlockUpdate & blocks) const;
  void execute(const std::shared_ptr<GoalHandle> & goal_handle);
  /// Smooths and validates a found path, fills the result from it and logs its metrics; returns the final path.
  /// Smooths a searched path (a reused one is smooth already) and fills the result's metrics.
  delivery_bot_geometry::Path post_process(
    const HybridAStar & planner, const PlanResult & planned, bool reused, PlanPath::Result & result) const;
  /// The resampled path, followed by the route guide (if any) interpolated at the same spacing, after a repeated
  /// pose: consumers split the runs there as at a cusp, so no step leaves the kinematic part (delivery_bot_core#84).
  [[nodiscard]] nav_msgs::msg::Path to_message(
    const delivery_bot_geometry::Path & path, const std::vector<delivery_bot_geometry::Pose2> & route) const;
  /// viz: the search tree of a search (not of a reused path) on /viz/planner/search_tree (delivery_bot_core#6).
  void publish_tree(
    const PlanResult & planned, const delivery_bot_geometry::Pose2 & start,
    const delivery_bot_geometry::Pose2 & goal) const;

  // Parameters.
  std::string map_frame_;
  std::string base_frame_;
  double default_time_limit_{1.0};
  double path_resolution_{0.05};
  double escape_band_{0.1};  // m, start escape (start_escape.hpp)
  PlannerParams planner_params_;
  bool smooth_enabled_{true};
  bool viz_{false};  // debug markers, off on the robot
  SmoothParams smooth_params_;
  delivery_bot_collision::FootprintParams footprint_params_;
  delivery_bot_collision::CheckerParams checker_params_;
  delivery_bot_costmap::CostmapParams coarse_params_;
  RouteGuideParams route_params_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr coarse_subscription_;        // null without a topic
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr coarse_zones_subscription_;  // null without a topic
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr zones_subscription_;         // null without a topic
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_subscription_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_subscription_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr tree_publisher_;  // only with viz
  rclcpp::Publisher<delivery_bot_interfaces::msg::Heartbeat>::SharedPtr heartbeat_publisher_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp_action::Server<PlanPath>::SharedPtr action_server_;

  // Only used by the coarse map callbacks, which share the default (mutually exclusive) callback group.
  std::optional<delivery_bot_collision::Grid> coarse_map_;    // the newest /map/coarse
  std::optional<delivery_bot_collision::Grid> coarse_zones_;  // the newest /map/zones/coarse, none: no zones

  std::mutex state_mutex_;                // guards everything below
  std::shared_ptr<HybridAStar> planner_;  // rebuilt for every new map
  // The checker on the /map/coarse costs, its distances capped (coarse_checker); null without a coarse map.
  std::shared_ptr<const delivery_bot_collision::CollisionChecker> coarse_;
  std::shared_ptr<const delivery_bot_collision::Grid> zones_;  // the newest /map/zones, null without one

  std::string map_status_{"no map received yet"};
  bool map_problem_{false};
  PlanarTf tf_;
  // The last successful plan, for fast re-plans to the same goal.
  // The route to the current goal (delivery_bot_core#67): kept across map updates; reuse_previous checks it against
  // each new map.
  std::optional<delivery_bot_geometry::Path> last_path_;
  // The route guide after last_path_ (goal outside the window): last_path_ is kinematic only up to its end.
  std::vector<delivery_bot_geometry::Pose2> last_route_;
  ReuseParams reuse_params_;
  delivery_bot_geometry::Pose2 last_goal_;
  // Passages the route guide routes around for the current goal (delivery_bot_core#77); a new goal or coarse map
  // clears them.
  RouteBlocks route_blocks_;

  std::mutex plan_mutex_;  // one search at a time
  // route_2d's scratch memory, sized to the coarse map once; used only under plan_mutex_ (by the const search()).
  mutable RouteWorkspace route_workspace_;
};

}  // namespace delivery_bot_planner

#endif  // DELIVERY_BOT_PLANNER_PLANNER_NODE_HPP_
