// The planner node in-process: map in, PlanPath goals out, /plan published, start from TF.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <delivery_bot_interfaces/action/plan_path.hpp>
#include <delivery_bot_interfaces/msg/heartbeat.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "delivery_bot_geometry/angle.hpp"
#include "delivery_bot_geometry/path.hpp"
#include "delivery_bot_geometry/se2.hpp"
#include "delivery_bot_planner/planner_node.hpp"

using delivery_bot_interfaces::action::PlanPath;
namespace dbg = delivery_bot_geometry;
using namespace std::chrono_literals;

namespace
{

geometry_msgs::msg::PoseStamped pose(const std::string & frame, double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = frame;
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2.0);
  p.pose.orientation.w = std::cos(yaw / 2.0);
  return p;
}

dbg::Pose2 to_pose2(const geometry_msgs::msg::PoseStamped & p)
{
  return {p.pose.position.x, p.pose.position.y, 2.0 * std::atan2(p.pose.orientation.z, p.pose.orientation.w)};
}

// The step controller's reference check (Reference::from_poses in delivery_bot_step_controller/src/reference.rs) on
// poses[first..last]: every interval becomes the arc whose chord it is and whose turn is the yaw change, the arcs are
// chained from the first pose, and the result is the largest distance of a rebuilt pose to its pose. The controller
// refuses a step above 2 cm (MAX_DEVIATION). Repeated poses (closer than 1e-6 m) are skipped, as there.
double rebuild_error(const std::vector<geometry_msgs::msg::PoseStamped> & poses, std::size_t first, std::size_t last)
{
  dbg::Pose2 rebuilt = to_pose2(poses[first]);
  double worst = 0.0;
  for (std::size_t i = first; i < last; ++i) {
    const dbg::Pose2 a = to_pose2(poses[i]);
    const dbg::Pose2 b = to_pose2(poses[i + 1]);
    const double chord = dbg::distance(a, b);
    if (chord < 1e-6) {
      continue;
    }
    const double turn = dbg::angle_diff(b.yaw, a.yaw);
    const double mean = a.yaw + 0.5 * turn;
    const double direction = (b.x - a.x) * std::cos(mean) + (b.y - a.y) * std::sin(mean) >= 0.0 ? 1.0 : -1.0;
    const double half = 0.5 * turn;
    const double sinc = std::abs(half) < 1e-4 ? 1.0 - half * half / 6.0 : std::sin(half) / half;
    const double length = direction * chord / sinc;
    rebuilt = dbg::advance(rebuilt, turn / length, length);
    worst = std::max(worst, std::hypot(rebuilt.x - b.x, rebuilt.y - b.y));
  }
  return worst;
}

// 20 x 20 m at 0.1 m with a wall around it.
nav_msgs::msg::OccupancyGrid map()
{
  nav_msgs::msg::OccupancyGrid m;
  m.header.frame_id = "map";
  m.info.resolution = 0.1F;
  m.info.width = 200;
  m.info.height = 200;
  m.info.origin.orientation.w = 1.0;
  constexpr std::size_t kSize = 200;
  m.data.assign(kSize * kSize, 0);
  for (std::size_t i = 0; i < kSize; ++i) {
    m.data[i] = 100;
    m.data[(kSize - 1) * kSize + i] = 100;
    m.data[i * kSize] = 100;
    m.data[i * kSize + kSize - 1] = 100;
  }
  return m;
}

// delivery_bot_core#77: corridors with a cost rising from 0 on the centre line to 50 at the walls, `width` x `height`
// cells from the origin. The short way to the goal (30, 14) is a 1 m corridor with a 120 degree bend at (7.7, 7.7) and
// a right-angle turn at (3.1, 14), where the robot gets stuck; the long way runs along y = 6 m to x = 36 m and back.
nav_msgs::msg::OccupancyGrid corridors(float resolution, std::uint32_t width, std::uint32_t height)
{
  const double deg = std::acos(-1.0) / 180.0;
  const std::array<double, 2> bend{3.0 + 5.0 * std::cos(20.0 * deg), 6.0 + 5.0 * std::sin(20.0 * deg)};
  const std::array<double, 2> leg{bend[0] + 6.0 * std::cos(140.0 * deg), bend[1] + 6.0 * std::sin(140.0 * deg)};
  struct Piece
  {
    std::array<double, 2> a;
    std::array<double, 2> b;
    double width;
  };
  const std::vector<Piece> pieces{
    {{1.0, 6.0}, {36.0, 6.0}, 1.4}, {{36.0, 6.0}, {36.0, 14.0}, 1.4},    {{3.0, 6.0}, bend, 1.0}, {bend, leg, 1.0},
    {leg, {leg[0], 14.0}, 1.0},     {{leg[0], 14.0}, {36.0, 14.0}, 1.0},
  };
  nav_msgs::msg::OccupancyGrid m;
  m.header.frame_id = "map";
  m.info.resolution = resolution;
  m.info.width = width;
  m.info.height = height;
  m.info.origin.orientation.w = 1.0;
  m.data.assign(std::size_t{width} * height, 100);
  for (std::uint32_t y = 0; y < height; ++y) {
    for (std::uint32_t x = 0; x < width; ++x) {
      const double cx = (x + 0.5) * resolution;
      const double cy = (y + 0.5) * resolution;
      double relative = 2.0;  // distance to the centre line / half the width, the smallest over the pieces
      for (const Piece & p : pieces) {
        const double dx = p.b[0] - p.a[0];
        const double dy = p.b[1] - p.a[1];
        const double t = std::clamp(((cx - p.a[0]) * dx + (cy - p.a[1]) * dy) / (dx * dx + dy * dy), 0.0, 1.0);
        relative = std::min(relative, std::hypot(cx - p.a[0] - t * dx, cy - p.a[1] - t * dy) / (p.width / 2.0));
      }
      if (relative < 1.0) {
        m.data[std::size_t{y} * width + x] = static_cast<std::int8_t>(std::lround(50.0 * relative));
      }
    }
  }
  return m;
}

class PlannerNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {{"map_topic", std::string("/test/map")},
       {"coarse_map_topic", std::string("/test/map/coarse")},
       {"coarse_zones_topic", std::string("/test/map/zones/coarse")},
       {"zones_topic", std::string("/test/map/zones")},
       {"default_time_limit", 5.0},
       {"route_guide.block_radius", 1.2},  // the corridors of the reroute test are close together
       {"viz", viz()}});
    planner_ = std::make_shared<delivery_bot_planner::PlannerNode>(options);
    helper_ = std::make_shared<rclcpp::Node>("planner_test_helper");
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    map_publisher_ = helper_->create_publisher<nav_msgs::msg::OccupancyGrid>("/test/map", latched);
    coarse_publisher_ = helper_->create_publisher<nav_msgs::msg::OccupancyGrid>("/test/map/coarse", latched);
    coarse_zones_publisher_ =
      helper_->create_publisher<nav_msgs::msg::OccupancyGrid>("/test/map/zones/coarse", latched);
    zones_publisher_ = helper_->create_publisher<nav_msgs::msg::OccupancyGrid>("/test/map/zones", latched);
    tf_publisher_ = helper_->create_publisher<tf2_msgs::msg::TFMessage>("/tf", 100);
    plan_subscription_ = helper_->create_subscription<nav_msgs::msg::Path>(
      "/plan", latched, [this](const nav_msgs::msg::Path & path) { plans_received_ += path.poses.empty() ? 0 : 1; });
    tree_subscription_ = helper_->create_subscription<visualization_msgs::msg::MarkerArray>(
      "/viz/planner/search_tree", latched, [this](const visualization_msgs::msg::MarkerArray & markers) {
        const std::lock_guard<std::mutex> lock(detail_mutex_);
        last_tree_ = markers;
      });
    heartbeat_subscription_ = helper_->create_subscription<delivery_bot_interfaces::msg::Heartbeat>(
      "/heartbeat", 10, [this](const delivery_bot_interfaces::msg::Heartbeat & h) {
        const std::lock_guard<std::mutex> lock(detail_mutex_);
        last_detail_ = h.detail;
      });
    client_ = rclcpp_action::create_client<PlanPath>(helper_, "/plan_path");
    executor_.add_node(planner_);
    executor_.add_node(helper_);
    spinner_ = std::thread([this] { executor_.spin(); });
    ASSERT_TRUE(client_->wait_for_action_server(5s));
  }

  [[nodiscard]] virtual bool viz() const { return false; }

  void TearDown() override
  {
    executor_.cancel();
    spinner_.join();
  }

  rclcpp_action::ClientGoalHandle<PlanPath>::WrappedResult plan(const PlanPath::Goal & goal)
  {
    auto handle = client_->async_send_goal(goal).get();
    EXPECT_TRUE(handle);
    auto result = client_->async_get_result(handle);
    EXPECT_EQ(result.wait_for(20s), std::future_status::ready);
    return result.get();
  }

  void publish_map_and_wait(const nav_msgs::msg::OccupancyGrid & fine = map())
  {
    map_publisher_->publish(fine);
    std::string detail;
    for (int i = 0; i < 100 && detail.rfind("map 200", 0) != 0; ++i) {
      std::this_thread::sleep_for(50ms);
      const std::lock_guard<std::mutex> lock(detail_mutex_);
      detail = last_detail_;
    }
    ASSERT_EQ(detail.rfind("map 200", 0), 0U) << detail;
  }

  std::shared_ptr<delivery_bot_planner::PlannerNode> planner_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_publisher_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr coarse_publisher_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr coarse_zones_publisher_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr zones_publisher_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_subscription_;
  rclcpp::Subscription<delivery_bot_interfaces::msg::Heartbeat>::SharedPtr heartbeat_subscription_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr tree_subscription_;
  rclcpp_action::Client<PlanPath>::SharedPtr client_;
  rclcpp::executors::MultiThreadedExecutor executor_;
  std::thread spinner_;
  std::atomic<int> plans_received_{0};
  std::mutex detail_mutex_;
  std::string last_detail_;                                        // heartbeat detail, written by the executor thread
  std::optional<visualization_msgs::msg::MarkerArray> last_tree_;  // guarded by detail_mutex_
};

// viz: true (delivery_bot_core#6): the planner also publishes its search tree.
class PlannerNodeVizTest : public PlannerNodeTest
{
protected:
  [[nodiscard]] bool viz() const override { return true; }
};

}  // namespace

TEST_F(PlannerNodeTest, NoMapGivesAnError)
{
  PlanPath::Goal goal;
  goal.start = pose("map", 2.0, 2.0, 0.0);
  goal.goal = pose("map", 15.0, 15.0, 0.0);
  const auto result = plan(goal);
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.result->error_code, PlanPath::Result::ERROR_NO_PATH);
}

TEST_F(PlannerNodeTest, PlansAndPublishes)
{
  publish_map_and_wait();
  PlanPath::Goal goal;
  goal.start = pose("map", 3.0, 3.0, 0.0);
  goal.goal = pose("map", 15.0, 14.0, 1.5);
  goal.time_limit = 2.0F;
  const auto result = plan(goal);
  ASSERT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(result.result->error_code, PlanPath::Result::ERROR_NONE);
  const auto & poses = result.result->path.poses;
  ASSERT_GE(poses.size(), 2U);
  EXPECT_EQ(result.result->path.header.frame_id, "map");
  EXPECT_NEAR(poses.front().pose.position.x, 3.0, 1e-9);
  EXPECT_NEAR(poses.back().pose.position.x, 15.0, 0.2);
  EXPECT_NEAR(poses.back().pose.position.y, 14.0, 0.2);
  // Resampled uniformly at path_resolution (0.05 m): the steps are equal (up to the chord of an arc) except at a cusp,
  // where the pose repeats.
  double path_length = 0.0;
  for (std::size_t i = 1; i < poses.size(); ++i) {
    const double ds = std::hypot(
      poses[i].pose.position.x - poses[i - 1].pose.position.x, poses[i].pose.position.y - poses[i - 1].pose.position.y);
    EXPECT_LE(ds, 0.05 + 1e-9);
    EXPECT_TRUE(ds < 1e-12 || ds > 0.025) << i;
    path_length += ds;
  }
  EXPECT_GT(result.result->cost, 0.0F);
  // The metrics describe the returned path.
  EXPECT_NEAR(result.result->length, path_length, 0.01);
  EXPECT_GT(result.result->max_curvature, 0.0F);  // the goal is to the side and turned
  EXPECT_LE(result.result->max_curvature, 1.0F / 1.25F + 1e-6F);
  EXPECT_GT(result.result->min_clearance, 0.0F);
  for (int i = 0; i < 40 && plans_received_ == 0; ++i) {
    std::this_thread::sleep_for(50ms);
  }
  EXPECT_GT(plans_received_, 0);
}

TEST_F(PlannerNodeTest, StartsFromTheCurrentPose)
{
  publish_map_and_wait();
  tf2_msgs::msg::TFMessage tf;
  geometry_msgs::msg::TransformStamped map_odom;
  map_odom.header.frame_id = "map";
  map_odom.child_frame_id = "odom";
  map_odom.transform.translation.x = 1.0;
  map_odom.transform.rotation.w = 1.0;
  geometry_msgs::msg::TransformStamped odom_base;
  odom_base.header.frame_id = "odom";
  odom_base.child_frame_id = "base_link";
  odom_base.transform.translation.x = 3.0;
  odom_base.transform.translation.y = 5.0;
  odom_base.transform.rotation.z = std::sin(0.25);
  odom_base.transform.rotation.w = std::cos(0.25);
  tf.transforms = {map_odom, odom_base};
  for (int i = 0; i < 5; ++i) {
    tf_publisher_->publish(tf);
    std::this_thread::sleep_for(20ms);
  }
  PlanPath::Goal goal;  // empty start frame_id: from where the robot is
  goal.goal = pose("map", 14.0, 12.0, 0.0);
  const auto result = plan(goal);
  ASSERT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  const auto & first = result.result->path.poses.front().pose;
  EXPECT_NEAR(first.position.x, 4.0, 1e-9);
  EXPECT_NEAR(first.position.y, 5.0, 1e-9);
  EXPECT_NEAR(2.0 * std::atan2(first.orientation.z, first.orientation.w), 0.5, 1e-9);
}

// delivery_bot_core#67: the route is kept across map updates (the costmap republishes on every update) and only
// searched again for a reason, which the result names.
TEST_F(PlannerNodeTest, KeepsTheRouteAndNamesTheReasonForASearch)
{
  publish_map_and_wait();
  PlanPath::Goal goal;
  goal.start = pose("map", 3.0, 3.0, 0.0);
  goal.goal = pose("map", 16.0, 3.0, 0.0);
  const auto first = plan(goal);
  ASSERT_EQ(first.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_FALSE(first.result->reused);
  EXPECT_EQ(first.result->replan_reason, "first plan");

  // The same map again (as after every costmap update), the robot 1 m on: the route is kept.
  map_publisher_->publish(map());
  std::this_thread::sleep_for(300ms);
  const auto & on_route = first.result->path.poses[20].pose;  // 1 m along at 0.05 m spacing
  goal.start = pose("map", on_route.position.x, on_route.position.y, 0.0);
  const auto second = plan(goal);
  ASSERT_EQ(second.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(second.result->reused) << second.result->replan_reason;
  EXPECT_TRUE(second.result->replan_reason.empty());

  // An obstacle on the route 2 m ahead: a search around it, and why.
  nav_msgs::msg::OccupancyGrid blocked = map();
  for (std::size_t y = 25; y < 36; ++y) {
    for (std::size_t x = 60; x < 64; ++x) {
      blocked.data[y * 200 + x] = 100;
    }
  }
  map_publisher_->publish(blocked);
  std::this_thread::sleep_for(300ms);
  const auto third = plan(goal);
  ASSERT_EQ(third.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_FALSE(third.result->reused);
  EXPECT_EQ(third.result->replan_reason.rfind("blocked ", 0), 0U) << third.result->replan_reason;

  // A new goal.
  goal.goal = pose("map", 16.0, 16.0, 0.0);
  const auto fourth = plan(goal);
  EXPECT_FALSE(fourth.result->reused);
  EXPECT_EQ(fourth.result->replan_reason, "goal changed");
}

// delivery_bot_core#73: a goal outside the costmap window is routed on the coarse map with the window laid over it
// (delivery_bot_core#65: a 2D route there, Hybrid A* only in the window).
TEST_F(PlannerNodeTest, PlansToAGoalOutsideTheWindowOnTheCoarseMap)
{
  // Coarse: 40 x 20 m at 0.2 m with a wall around it and a wall at x = 25 m with a gap at the top.
  nav_msgs::msg::OccupancyGrid coarse;
  coarse.header.frame_id = "map";
  coarse.info.resolution = 0.2F;
  coarse.info.width = 200;
  coarse.info.height = 100;
  coarse.info.origin.orientation.w = 1.0;
  coarse.data.assign(std::size_t{200} * 100, 0);
  for (std::size_t y = 0; y < 100; ++y) {
    for (std::size_t x = 0; x < 200; ++x) {
      const bool border = x == 0 || y == 0 || x == 199 || y == 99;
      const bool wall = x == 125 && y < 75;
      coarse.data[y * 200 + x] = border || wall ? 100 : 0;
    }
  }
  coarse_publisher_->publish(coarse);
  std::this_thread::sleep_for(300ms);
  // Fine window: 20 x 20 m at 0.1 m from the origin, free but for the coarse map's outer wall, and an obstacle the
  // robot sees at (12, 10) that the coarse map doesn't have.
  nav_msgs::msg::OccupancyGrid fine = map();
  for (std::size_t i = 0; i < 200; ++i) {
    fine.data[std::size_t{199} * 200 + i] = 0;  // top and right are open: the coarse map continues there
    fine.data[i * 200 + 200 - 1] = 0;
  }
  for (std::size_t y = 95; y < 105; ++y) {
    for (std::size_t x = 115; x < 125; ++x) {
      fine.data[y * 200 + x] = 100;
    }
  }
  publish_map_and_wait(fine);

  PlanPath::Goal goal;
  goal.start = pose("map", 5.0, 10.0, 0.0);
  goal.goal = pose("map", 35.0, 5.0, 0.0);  // behind the wall: through the gap at the top
  const auto result = plan(goal);
  ASSERT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  const auto & poses = result.result->path.poses;
  EXPECT_NEAR(poses.back().pose.position.x, 35.0, 0.2);
  EXPECT_NEAR(poses.back().pose.position.y, 5.0, 0.2);
  double top = 0.0;
  for (const auto & p : poses) {
    top = std::max(top, p.pose.position.y);
    // Never through the seen obstacle (a footprint check would be exact; its centre cells are enough here).
    EXPECT_FALSE(
      p.pose.position.x > 11.6 && p.pose.position.x < 12.4 && p.pose.position.y > 9.6 && p.pose.position.y < 10.4);
  }
  EXPECT_GT(top, 15.0);  // the gap is above y = 15 m
  // The route guide (delivery_bot_core#65): the kinematic part ends at a subgoal in the window, the rest of the route
  // follows at the same spacing, and the length covers both.
  double length = 0.0;
  for (std::size_t i = 1; i < poses.size(); ++i) {
    const double ds = std::hypot(
      poses[i].pose.position.x - poses[i - 1].pose.position.x, poses[i].pose.position.y - poses[i - 1].pose.position.y);
    EXPECT_LE(ds, 0.05 + 1e-6) << i;
    length += ds;
  }
  EXPECT_NEAR(result.result->length, length, 0.05);
  EXPECT_GT(length, 30.0);
  // delivery_bot_core#84: the route guide's poses have no kinematics, so a repeated pose separates them from the
  // kinematic part as at a cusp: the executive cuts no step across. Every step (16 poses, 0.75 m) the executive can cut
  // from the runs before it passes the step controller's reference check.
  std::vector<std::size_t> repeated;
  for (std::size_t i = 1; i < poses.size(); ++i) {
    if (dbg::distance(to_pose2(poses[i - 1]), to_pose2(poses[i])) < 1e-9) {
      repeated.push_back(i);
    }
  }
  ASSERT_FALSE(repeated.empty());
  const std::size_t route_start = repeated.back();  // the route guide is driven forward, without cusps
  for (std::size_t i = 0; i + 1 < route_start; ++i) {
    EXPECT_LE(rebuild_error(poses, i, std::min(i + 15, route_start - 1)), 0.02) << i;
  }

  // 1 m on along the route: the kinematic part ahead (at most the 20 m window) is shorter than min_kinematic_ahead,
  // so the route isn't kept but searched again.
  const auto & on_route = poses[20].pose;
  goal.start = pose(
    "map", on_route.position.x, on_route.position.y, 2.0 * std::atan2(on_route.orientation.z, on_route.orientation.w));
  const auto again = plan(goal);
  ASSERT_EQ(again.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_FALSE(again.result->reused);
  EXPECT_EQ(again.result->replan_reason.rfind("route guide ahead", 0), 0U) << again.result->replan_reason;

  // Without a coarse map a goal outside the window can't be reached (another goal: the route above would be reused).
  coarse_publisher_->publish(nav_msgs::msg::OccupancyGrid());
  std::this_thread::sleep_for(300ms);
  goal.goal = pose("map", 35.0, 6.0, 0.0);
  const auto without = plan(goal);
  EXPECT_EQ(without.code, rclcpp_action::ResultCode::ABORTED);
}

// delivery_bot_core#65: on the coarse map, forbidden zones are obstacles; a street is crossed only at a crosswalk.
TEST_F(PlannerNodeTest, RoutesOutsideTheWindowStayOnAllowedZones)  // NOLINT(readability-function-cognitive-complexity)
{
  // Coarse: 40 x 20 m at 0.2 m with a wall around it. Zones: sidewalk (3), a street (2) across x in [25, 27) m.
  nav_msgs::msg::OccupancyGrid coarse;
  coarse.header.frame_id = "map";
  coarse.info.resolution = 0.2F;
  coarse.info.width = 200;
  coarse.info.height = 100;
  coarse.info.origin.orientation.w = 1.0;
  coarse.data.assign(std::size_t{200} * 100, 0);
  nav_msgs::msg::OccupancyGrid zones = coarse;
  for (std::size_t y = 0; y < 100; ++y) {
    for (std::size_t x = 0; x < 200; ++x) {
      coarse.data[y * 200 + x] = x == 0 || y == 0 || x == 199 || y == 99 ? 100 : 0;
      zones.data[y * 200 + x] = x >= 125 && x < 135 ? 2 : 3;
    }
  }
  coarse_zones_publisher_->publish(zones);
  coarse_publisher_->publish(coarse);
  std::this_thread::sleep_for(300ms);
  nav_msgs::msg::OccupancyGrid fine = map();  // the window: 20 x 20 m from the origin, top and right open
  for (std::size_t i = 0; i < 200; ++i) {
    fine.data[std::size_t{199} * 200 + i] = 0;
    fine.data[i * 200 + 200 - 1] = 0;
  }
  publish_map_and_wait(fine);

  PlanPath::Goal goal;
  goal.start = pose("map", 5.0, 10.0, 0.0);
  goal.goal = pose("map", 35.0, 5.0, 0.0);  // across the street
  const auto blocked = plan(goal);
  EXPECT_EQ(blocked.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(blocked.result->error_code, PlanPath::Result::ERROR_NO_PATH);

  // A marked crosswalk (4) at y in [12, 16) m: the route crosses there.
  for (std::size_t y = 60; y < 80; ++y) {
    for (std::size_t x = 125; x < 135; ++x) {
      zones.data[y * 200 + x] = 4;
    }
  }
  coarse_zones_publisher_->publish(zones);
  std::this_thread::sleep_for(300ms);
  goal.goal = pose("map", 35.0, 6.0, 0.0);
  const auto across = plan(goal);
  ASSERT_EQ(across.code, rclcpp_action::ResultCode::SUCCEEDED);
  for (const auto & p : across.result->path.poses) {
    if (p.pose.position.x > 24.9 && p.pose.position.x < 27.1) {
      EXPECT_GT(p.pose.position.y, 12.0);
      EXPECT_LT(p.pose.position.y, 16.0);
    }
  }

  // No zone layer any more (width 0): the street is free.
  coarse_zones_publisher_->publish(nav_msgs::msg::OccupancyGrid());
  std::this_thread::sleep_for(300ms);
  goal.goal = pose("map", 35.0, 7.0, 0.0);
  const auto free = plan(goal);
  ASSERT_EQ(free.code, rclcpp_action::ResultCode::SUCCEEDED);
  double top = 0.0;
  for (const auto & p : free.result->path.poses) {
    top = std::max(top, p.pose.position.y);
  }
  EXPECT_LT(top, 12.0);  // no detour to the crosswalk
}

// A start whose padded footprint ended a few cm over a forbidden zone border (tracking error after a step along it):
// escaped with the zone window, an invalid start without it or on an obstacle.
TEST_F(PlannerNodeTest, EscapesAStartOnForbiddenZoneCells)  // NOLINT(readability-function-cognitive-complexity)
{
  nav_msgs::msg::OccupancyGrid fine = map();
  nav_msgs::msg::OccupancyGrid zones = fine;
  for (std::size_t y = 0; y < 200; ++y) {
    for (std::size_t x = 0; x < 200; ++x) {
      const bool meadow = y >= 120;  // y >= 12 m: forbidden (8), lethal in the costmap
      zones.data[y * 200 + x] = meadow ? 8 : 3;
      if (meadow) {
        fine.data[y * 200 + x] = 100;
      }
    }
  }
  publish_map_and_wait(fine);
  PlanPath::Goal goal;
  goal.start = pose("map", 5.0, 12.0 - 0.30, 0.0);  // the padding (0.32 m) reaches 2 cm over y = 12 m
  goal.goal = pose("map", 15.0, 6.0, 0.0);
  const auto without_zones = plan(goal);
  EXPECT_EQ(without_zones.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(without_zones.result->error_code, PlanPath::Result::ERROR_INVALID_START);

  zones_publisher_->publish(zones);
  std::this_thread::sleep_for(300ms);
  const auto escaped = plan(goal);
  ASSERT_EQ(escaped.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_FALSE(escaped.result->path.poses.empty());
  double top = 0.0;
  for (std::size_t i = 10; i < escaped.result->path.poses.size(); ++i) {  // after the first 0.5 m
    top = std::max(top, escaped.result->path.poses[i].pose.position.y);
  }
  EXPECT_LT(top, 12.0 - 0.32);  // off the meadow with the padding

  // A pole on the sidewalk under the footprint: that is an obstacle, not a zone.
  fine.data[std::size_t{116} * 200 + 52] = 100;  // [5.2, 5.3] x [11.6, 11.7]
  map_publisher_->publish(fine);
  std::this_thread::sleep_for(300ms);
  const auto pole = plan(goal);
  EXPECT_EQ(pole.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(pole.result->error_code, PlanPath::Result::ERROR_INVALID_START);
  zones_publisher_->publish(nav_msgs::msg::OccupancyGrid());
  std::this_thread::sleep_for(100ms);
}

// delivery_bot_core#77: every subgoal on the short way fails, so the route guide blocks its right-angle turn and takes
// the long way. The disk is kept for the goal, so the next plan takes the long way at once; a new coarse map or a new goal
// clears it.
TEST_F(
  PlannerNodeTest, KeepsBlockedPassagesPerGoalUntilANewCoarseMap)  // NOLINT(readability-function-cognitive-complexity)
{
  const auto coarse = corridors(0.2F, 200, 100);  // 40 x 20 m
  coarse_publisher_->publish(coarse);
  std::this_thread::sleep_for(300ms);
  publish_map_and_wait(corridors(0.1F, 200, 200));  // the window: 20 x 20 m from the origin

  PlanPath::Goal goal;
  goal.start = pose("map", 2.0, 6.0, 0.0);
  goal.goal = pose("map", 30.0, 14.0, 0.0);
  // The highest point of the plan in the window: about 6 m on the long way, above 9 m on the short one.
  const auto highest_in_window = [](const nav_msgs::msg::Path & path) {
    double top = 0.0;
    for (const auto & p : path.poses) {
      if (p.pose.position.x < 20.0) {
        top = std::max(top, p.pose.position.y);
      }
    }
    return top;
  };
  const auto turn_disk = [this] {
    const auto disks = planner_->blocked_disks();
    ASSERT_EQ(disks.size(), 1U);
    EXPECT_LT(std::hypot(disks[0].centre.x() - 3.1, disks[0].centre.y() - 14.0), 1.2);  // at the right-angle turn
    EXPECT_EQ(disks[0].radius, 1.2);
  };
  EXPECT_TRUE(planner_->blocked_disks().empty());
  const auto rerouted = plan(goal);
  ASSERT_EQ(rerouted.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_LT(highest_in_window(rerouted.result->path), 7.5);
  EXPECT_NEAR(rerouted.result->path.poses.back().pose.position.x, 30.0, 1e-6);
  turn_disk();

  // Planned again (the kinematic part is shorter than min_kinematic_ahead): the same way, the disk stays.
  const auto again = plan(goal);
  ASSERT_EQ(again.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_FALSE(again.result->reused);
  EXPECT_LT(highest_in_window(again.result->path), 7.5);
  turn_disk();

  // The coarse map arrives again (a /load_map): the disks belong to the old one.
  coarse_publisher_->publish(coarse);
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(planner_->blocked_disks().empty());
  const auto reloaded = plan(goal);
  ASSERT_EQ(reloaded.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_LT(highest_in_window(reloaded.result->path), 7.5);
  turn_disk();  // found again

  // A request to another goal clears them; a rejected one doesn't.
  PlanPath::Goal wrong = goal;
  wrong.goal.header.frame_id = "odom";
  EXPECT_EQ(plan(wrong).code, rclcpp_action::ResultCode::ABORTED);
  turn_disk();
  PlanPath::Goal near = goal;
  near.goal = pose("map", 12.0, 6.0, 0.0);
  ASSERT_EQ(plan(near).code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(planner_->blocked_disks().empty());
}

TEST_F(PlannerNodeTest, RejectsGoalsInOtherFrames)
{
  publish_map_and_wait();
  PlanPath::Goal goal;
  goal.start = pose("map", 3.0, 3.0, 0.0);
  goal.goal = pose("odom", 10.0, 10.0, 0.0);
  const auto result = plan(goal);
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.result->error_code, PlanPath::Result::ERROR_INVALID_GOAL);
}

TEST_F(PlannerNodeTest, NoSearchTreeWithoutViz)
{
  // Waiting for the map also makes sure the executor spins before TearDown cancels it.
  publish_map_and_wait();
  EXPECT_EQ(helper_->count_publishers("/viz/planner/search_tree"), 0U);
}

TEST_F(PlannerNodeVizTest, PublishesTheSearchTree)
{
  publish_map_and_wait();
  PlanPath::Goal goal;
  goal.start = pose("map", 3.0, 3.0, 0.0);
  goal.goal = pose("map", 15.0, 14.0, 1.5);
  goal.time_limit = 2.0F;
  ASSERT_EQ(plan(goal).code, rclcpp_action::ResultCode::SUCCEEDED);
  std::optional<visualization_msgs::msg::MarkerArray> tree;
  for (int i = 0; i < 40 && !tree; ++i) {
    std::this_thread::sleep_for(50ms);
    const std::lock_guard<std::mutex> lock(detail_mutex_);
    tree = last_tree_;
  }
  ASSERT_TRUE(tree.has_value());
  // DELETEALL, the tree (absent when the first Reeds-Shepp shot already reaches the goal), start and goal arrows.
  // What the tree holds is checked in test_hybrid_astar.cpp (RecordingTheTreeDoesNotChangeTheSearch).
  const auto markers = tree.value_or(visualization_msgs::msg::MarkerArray{}).markers;
  ASSERT_GE(markers.size(), 3U);
  ASSERT_LE(markers.size(), 4U);
  EXPECT_EQ(markers.front().action, visualization_msgs::msg::Marker::DELETEALL);
  if (markers.size() == 4U) {
    EXPECT_EQ(markers[1].type, visualization_msgs::msg::Marker::LINE_LIST);
    EXPECT_EQ(markers[1].header.frame_id, "map");
    EXPECT_EQ(markers[1].points.size() % 2, 0U);
    EXPECT_EQ(markers[1].colors.size(), markers[1].points.size());
  }
  const auto & start = markers[markers.size() - 2];
  const auto & end = markers.back();
  EXPECT_EQ(start.header.frame_id, "map");
  EXPECT_NEAR(start.pose.position.x, 3.0, 1e-9);
  EXPECT_NEAR(end.pose.position.x, 15.0, 1e-9);
}
