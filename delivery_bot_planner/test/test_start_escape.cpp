// Starts on forbidden zone cells (delivery_bot_core#65, #66): escaped instead of an invalid start.

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_collision/footprint.hpp"
#include "delivery_bot_collision/grid.hpp"
#include "delivery_bot_planner/hybrid_astar.hpp"
#include "delivery_bot_planner/resample.hpp"
#include "delivery_bot_planner/start_escape.hpp"

namespace dbc = delivery_bot_collision;
namespace dbg = delivery_bot_geometry;
namespace dbp = delivery_bot_planner;

namespace
{

constexpr double kRes = 0.05;
constexpr int kSidewalk = 3;
constexpr int kMeadow = 8;
const std::vector<int> kAllowed{3, 4, 6, 10};

// 12 x 6 m at 0.05 m: sidewalk, a meadow (forbidden) above y = 3 m, as the costmap makes it: lethal.
struct Scene
{
  dbc::Grid costs{240, 120, kRes, 0.0, 0.0, std::int8_t{0}};
  dbc::Grid zones{240, 120, kRes, 0.0, 0.0, static_cast<std::int8_t>(kSidewalk)};

  Scene()
  {
    for (int y = 60; y < 120; ++y) {
      for (int x = 0; x < 240; ++x) {
        costs.set(x, y, 100);
        zones.set(x, y, kMeadow);
      }
    }
  }

  [[nodiscard]] std::shared_ptr<const dbc::CollisionChecker> checker() const
  {
    dbc::CheckerParams params;
    params.rule.occupied_threshold = 100;  // as the planner runs on the costmap (common.yaml)
    return std::make_shared<const dbc::CollisionChecker>(costs, dbc::FootprintParams{}.make(), params);
  }
};

// The padded footprint (y up to +0.32 m) reaches 2 cm over the border at y = 3 m; the robot itself (0.27 m) doesn't.
const dbg::Pose2 kOverTheBorder{2.0, 3.0 - 0.30, 0.0};
const dbg::Pose2 kGoal{9.0, 1.5, 0.0};

}  // namespace

TEST(StartEscape, ForbiddenZoneCodes)
{
  EXPECT_FALSE(dbp::forbidden_zone(0, kAllowed));  // no data
  EXPECT_FALSE(dbp::forbidden_zone(kSidewalk, kAllowed));
  EXPECT_TRUE(dbp::forbidden_zone(kMeadow, kAllowed));
  EXPECT_TRUE(dbp::forbidden_zone(2, kAllowed));  // street
}

TEST(StartEscape, AStartOverAZoneBorderIsEscapedAndTheRobotLeavesTheZone)
{
  const Scene scene;
  const auto checker = scene.checker();
  // Without the escape the start is invalid: every replan from here would fail.
  dbp::HybridAStar plain(checker);
  EXPECT_EQ(plain.plan(kOverTheBorder, kGoal).error, dbp::PlanError::kInvalidStart);

  const dbp::StartContact contact = dbp::classify_start(*checker, kOverTheBorder, &scene.zones, kAllowed);
  EXPECT_TRUE(contact.in_collision());
  ASSERT_TRUE(contact.escapable());
  EXPECT_TRUE(contact.obstacle_cells.empty());
  EXPECT_FALSE(contact.outside);
  for (const dbc::CellIndex & cell : contact.zone_cells) {
    EXPECT_EQ(cell.y, 60);  // only the first meadow row
  }
  const std::string text = dbp::describe(contact, checker->grid(), &scene.zones);
  EXPECT_NE(text.find("forbidden zone cell(s), first at"), std::string::npos) << text;
  EXPECT_NE(text.find("zone 8"), std::string::npos) << text;

  // Only the cells under the footprint exempt: every motion along the border touches new cells of the same row.
  dbp::HybridAStar strict(dbp::exempt_cells(*checker, contact.zone_cells));
  EXPECT_FALSE(strict.checker().in_collision(kOverTheBorder));
  EXPECT_EQ(strict.plan(kOverTheBorder, kGoal).error, dbp::PlanError::kNoPath);

  // With the band the robot can leave it.
  const std::vector<dbc::CellIndex> cells = dbp::escape_cells(*checker, kOverTheBorder, &scene.zones, kAllowed, 0.1);
  EXPECT_GT(cells.size(), contact.zone_cells.size());
  EXPECT_TRUE(dbp::escape_cells(*checker, kOverTheBorder, nullptr, kAllowed, 0.1).empty());  // no zone layer
  for (const dbc::CellIndex & cell : cells) {
    EXPECT_GE(cell.y, 60);  // zone cells only
    EXPECT_LE(cell.y, 62);  // 3.02 m + 0.1 m
    EXPECT_GE(cell.x, 35);  // 2.0 - 0.135 - 0.1 m
    EXPECT_LE(cell.x, 54);  // 2.0 + 0.625 + 0.1 m
  }
  const auto exempt = dbp::exempt_cells(*checker, cells);
  for (const dbc::CellIndex & cell : cells) {
    EXPECT_EQ(exempt->grid().at(cell.x, cell.y), 99);  // free for the rule, still expensive
  }
  dbp::HybridAStar escaping(exempt);
  const dbp::PlanResult result = escaping.plan(kOverTheBorder, kGoal);
  ASSERT_EQ(result.error, dbp::PlanError::kNone);
  // Once the padded footprint is off the zone, the path never touches it again (on the real costmap).
  bool left = false;
  double left_at = 0.0;
  for (const dbg::PathSample & sample : dbp::resample(result.path, kRes)) {
    const bool on_zone = checker->in_collision(sample.pose);
    if (!left && !on_zone) {
      left = true;
      left_at = sample.s;
    }
    EXPECT_FALSE(left && on_zone) << "back on the zone at s = " << sample.s;
  }
  EXPECT_TRUE(left);
  EXPECT_LT(left_at, 1.0);
  // Deterministic: the same path again.
  dbp::HybridAStar again(dbp::exempt_cells(*checker, cells));
  const dbp::PlanResult second = again.plan(kOverTheBorder, kGoal);
  ASSERT_EQ(second.error, dbp::PlanError::kNone);
  EXPECT_TRUE(dbg::approx_equal(second.path.end(), result.path.end(), 1e-12));
  EXPECT_EQ(second.path.segments().size(), result.path.segments().size());
  EXPECT_DOUBLE_EQ(second.cost, result.cost);
}

TEST(StartEscape, ExemptCellsStayBelowTheObstacleThreshold)
{
  const Scene scene;
  const dbc::CheckerParams params;  // occupied_threshold 65
  const dbc::CollisionChecker checker(scene.costs, dbc::FootprintParams{}.make(), params);
  const dbp::StartContact contact = dbp::classify_start(checker, kOverTheBorder, &scene.zones, kAllowed);
  ASSERT_TRUE(contact.escapable());
  const auto exempt = dbp::exempt_cells(checker, contact.zone_cells);
  EXPECT_EQ(exempt->grid().at(contact.zone_cells.front().x, contact.zone_cells.front().y), 64);
  EXPECT_FALSE(exempt->in_collision(kOverTheBorder));
}

TEST(StartEscape, AStartOnAnObstacleStaysInvalid)
{
  Scene scene;
  const auto checker = scene.checker();
  // Without a zone layer the lethal cells are obstacles.
  const dbp::StartContact unknown = dbp::classify_start(*checker, kOverTheBorder, nullptr, kAllowed);
  EXPECT_FALSE(unknown.escapable());
  EXPECT_TRUE(unknown.zone_cells.empty());
  EXPECT_FALSE(unknown.obstacle_cells.empty());
  EXPECT_NE(dbp::describe(unknown, checker->grid(), nullptr).find("no zone layer"), std::string::npos);
  // A zone layer of another geometry doesn't classify either.
  const dbc::Grid other(10, 10, kRes, 0.0, 0.0, static_cast<std::int8_t>(kMeadow));
  EXPECT_FALSE(dbp::classify_start(*checker, kOverTheBorder, &other, kAllowed).escapable());

  // An obstacle on the sidewalk under the footprint (a pole, a sensed obstacle) next to the zone cells.
  scene.costs.set(40, 55, 100);  // [2.0, 2.05] x [2.75, 2.8], inside the footprint
  const auto with_pole = scene.checker();
  const dbp::StartContact mixed = dbp::classify_start(*with_pole, kOverTheBorder, &scene.zones, kAllowed);
  EXPECT_FALSE(mixed.zone_cells.empty());
  ASSERT_EQ(mixed.obstacle_cells.size(), 1U);
  EXPECT_EQ(mixed.obstacle_cells.front().x, 40);
  EXPECT_EQ(mixed.obstacle_cells.front().y, 55);
  EXPECT_FALSE(mixed.escapable());
  const std::string text = dbp::describe(mixed, with_pole->grid(), &scene.zones);
  EXPECT_NE(text.find("1 obstacle cell(s), first at ("), std::string::npos) << text;
  EXPECT_NE(text.find("cost 100 zone 3"), std::string::npos) << text;
}

TEST(StartEscape, AStartReachingOutsideTheMapStaysInvalid)
{
  const Scene scene;
  const auto checker = scene.checker();
  // The rear (x = -0.135 m) pokes out of the left border; the left side touches the meadow too.
  const dbg::Pose2 start{0.1, 2.7, 0.0};
  const dbp::StartContact contact = dbp::classify_start(*checker, start, &scene.zones, kAllowed);
  EXPECT_TRUE(contact.outside);
  EXPECT_FALSE(contact.zone_cells.empty());
  EXPECT_FALSE(contact.escapable());
  EXPECT_NE(dbp::describe(contact, checker->grid(), &scene.zones).find("outside the map"), std::string::npos);
}

TEST(StartEscape, AFreeStartHasNoContact)
{
  const Scene scene;
  const auto checker = scene.checker();
  const dbp::StartContact contact = dbp::classify_start(*checker, {2.0, 1.5, 0.0}, &scene.zones, kAllowed);
  EXPECT_FALSE(contact.in_collision());
  EXPECT_FALSE(contact.escapable());
}
