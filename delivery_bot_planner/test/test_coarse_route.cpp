// Routes on a chunked map (delivery_bot_core#73): coarse costs, the fine window overlay, and long routes on the
// Augsburg coarse map.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_collision/footprint.hpp"
#include "delivery_bot_collision/grid.hpp"
#include "delivery_bot_planner/coarse_route.hpp"
#include "delivery_bot_planner/hybrid_astar.hpp"

namespace dbc = delivery_bot_collision;
namespace dbg = delivery_bot_geometry;
using delivery_bot_planner::coarse_costs;
using delivery_bot_planner::HybridAStar;
using delivery_bot_planner::nests;
using delivery_bot_planner::overlay;
using delivery_bot_planner::PlanError;

namespace
{

// The Augsburg coarse map: 2800 x 1200 cells at 0.25 m, origin (-350, -150), image row 0 = highest y.
std::optional<dbc::Grid> augsburg_coarse()
{
  std::ifstream file(AUGSBURG_COARSE_PGM, std::ios::binary);
  if (!file) {
    return std::nullopt;
  }
  std::string magic;
  int width = 0;
  int height = 0;
  int maximum = 0;
  file >> magic >> width >> height >> maximum;
  file.get();
  std::vector<char> raw((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  if (magic != "P5" || maximum != 255 || raw.size() != static_cast<std::size_t>(width) * height) {
    return std::nullopt;
  }
  dbc::Grid grid(width, height, 0.25, -350.0, -150.0, std::int8_t{-1});
  for (int row = 0; row < height; ++row) {
    for (int x = 0; x < width; ++x) {
      const auto pixel = static_cast<unsigned char>(raw[static_cast<std::size_t>(row) * width + x]);
      std::int8_t value = -1;
      if (pixel == 0) {
        value = 100;
      } else if (pixel == 254) {
        value = 0;
      }
      grid.set(x, height - 1 - row, value);
    }
  }
  return grid;
}

dbc::CheckerParams lethal_only()
{
  dbc::CheckerParams params;
  params.rule.occupied_threshold = 100;  // as the planner runs on the costmap (common.yaml)
  return params;
}

}  // namespace

TEST(CoarseRoute, NestsNeedsWholeRatioAndAlignedOrigin)
{
  const dbc::Grid coarse(4, 4, 1.0, 0.0, 0.0, std::int8_t{0});
  EXPECT_TRUE(nests(coarse, dbc::Grid(4, 4, 0.5, 1.0, 2.0, std::int8_t{0})));
  EXPECT_TRUE(nests(coarse, dbc::Grid(4, 4, 0.25, -1.0, 0.0, std::int8_t{0})));
  EXPECT_FALSE(nests(coarse, dbc::Grid(4, 4, 0.3, 0.0, 0.0, std::int8_t{0})));
  EXPECT_FALSE(nests(coarse, dbc::Grid(4, 4, 0.5, 0.5, 0.0, std::int8_t{0})));
  EXPECT_FALSE(nests(coarse, dbc::Grid(4, 4, 2.0, 0.0, 0.0, std::int8_t{0})));
  EXPECT_FALSE(nests(coarse, dbc::Grid()));
}

TEST(CoarseRoute, OverlayTakesLethalThenUnknownThenHighestCost)
{
  const dbc::Grid coarse(4, 4, 1.0, 0.0, 0.0, std::int8_t{7});
  dbc::Grid fine(4, 4, 0.5, 1.0, 1.0, std::int8_t{0});  // covers coarse cells (1..2, 1..2)
  fine.set(3, 0, 100);                                  // coarse (2, 1): lethal
  fine.set(0, 2, -1);                                   // coarse (1, 2): one unknown cell ...
  fine.set(1, 3, 30);                                   // ... beats a cost
  fine.set(2, 2, 20);                                   // coarse (2, 2): the highest cost
  fine.set(3, 3, 50);
  const dbc::Grid out = overlay(coarse, fine);
  EXPECT_EQ(out.at(1, 1), 0);
  EXPECT_EQ(out.at(2, 1), 100);
  EXPECT_EQ(out.at(1, 2), -1);
  EXPECT_EQ(out.at(2, 2), 50);
  for (int i = 0; i < 4; ++i) {  // outside the window: coarse
    EXPECT_EQ(out.at(0, i), 7);
    EXPECT_EQ(out.at(3, i), 7);
    EXPECT_EQ(out.at(i, 0), 7);
    EXPECT_EQ(out.at(i, 3), 7);
  }
}

TEST(CoarseRoute, OverlayKeepsPartlyCoveredAndOutsideCells)
{
  const dbc::Grid coarse(3, 3, 1.0, 0.0, 0.0, std::int8_t{7});
  // 3 x 3 fine cells at 0.5 m from (-1, 2): only coarse cell (-1, 2) would be covered fully, and it is outside.
  const dbc::Grid fine(3, 3, 0.5, -1.0, 2.0, std::int8_t{100});
  const dbc::Grid out = overlay(coarse, fine);
  EXPECT_EQ(out.data(), coarse.data());
  // Misaligned: unchanged.
  EXPECT_EQ(overlay(coarse, dbc::Grid(4, 4, 0.5, 0.25, 0.0, std::int8_t{100})).data(), coarse.data());
}

TEST(CoarseRoute, CoarseCostsInflateLikeTheCostmap)
{
  dbc::Grid map(20, 1, 0.25, 0.0, 0.0, std::int8_t{0});
  map.set(0, 0, 100);
  map.set(19, 0, -1);
  const dbc::Grid costs = coarse_costs(map, {});
  EXPECT_EQ(costs.at(0, 0), 100);
  EXPECT_GT(costs.at(1, 0), 0);
  EXPECT_LT(costs.at(1, 0), 100);
  EXPECT_GT(costs.at(1, 0), costs.at(2, 0));
  EXPECT_EQ(costs.at(10, 0), 0);  // beyond the 1 m inflation radius
  EXPECT_EQ(costs.at(19, 0), -1);
}

// Long routes across the Augsburg section from the map origin, on the coarse costs with a free fine window around
// the start. Reports the times: a full search on the coarse map is what a route to a far goal costs.
TEST(CoarseRoute, LongRoutesOnTheAugsburgCoarseMap)
{
  const auto map = augsburg_coarse();
  if (!map) {
    GTEST_SKIP() << "Augsburg coarse map not found at " << AUGSBURG_COARSE_PGM;
  }
  const auto t0 = std::chrono::steady_clock::now();
  const dbc::Grid costs = coarse_costs(*map, {});
  // The fine window: 150 m around the start's chunk at 0.05 m, as the costmap would publish it (static costs only).
  const dbc::Grid fine(3000, 3000, 0.05, -100.0, -100.0, std::int8_t{0});
  const dbc::Grid combined = overlay(costs, fine);
  const double prep_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  ASSERT_TRUE(nests(costs, fine));
  auto checker = std::make_shared<const dbc::CollisionChecker>(combined, dbc::FootprintParams{}.make(), lethal_only());
  std::printf("coarse costs + overlay: %.0f ms\n", prep_ms);

  const dbg::Pose2 start{-0.125, -0.125, 0.0};
  for (const dbg::Pose2 & goal :
       {dbg::Pose2{149.875, -0.125, 0.0}, dbg::Pose2{-150.125, 49.875, 3.14159}, dbg::Pose2{249.875, 59.875, 0.0}}) {
    HybridAStar planner(checker);  // as the node does: a planner per coarse search
    const auto s0 = std::chrono::steady_clock::now();
    const auto result = planner.plan(start, goal);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s0).count();
    std::printf(
      "to (%.0f, %.0f): error %d, %.1f m, %zu expansions, %.0f ms\n", goal.x, goal.y, static_cast<int>(result.error),
      result.path.length(), result.expanded, ms);
    EXPECT_EQ(result.error, PlanError::kNone);
    EXPECT_GE(result.path.length(), std::hypot(goal.x - start.x, goal.y - start.y) - 1.0);
  }
}

// delivery_bot_core#65: forbidden zones are lethal in the coarse costs, so a route crosses a street only at a
// crosswalk, and without one there is no legal route.
TEST(CoarseRoute, ForbiddenZonesAreCrossedOnlyAtCrosswalks)  // NOLINT(readability-function-cognitive-complexity)
{
  // 30 x 20 m at 0.25 m, all free. Zones: sidewalk (3), a street (2) across x in [12, 18) m.
  const dbc::Grid map(120, 80, 0.25, 0.0, 0.0, std::int8_t{0});
  dbc::Grid zones(120, 80, 0.25, 0.0, 0.0, std::int8_t{3});
  for (int y = 0; y < 80; ++y) {
    for (int x = 48; x < 72; ++x) {
      zones.set(x, y, 2);
    }
  }
  const dbg::Pose2 start{4.0, 10.0, 0.0};
  const dbg::Pose2 goal{26.0, 10.0, 0.0};
  const auto plan = [&](const dbc::Grid & z, const delivery_bot_costmap::CostmapParams & params) {
    auto checker = std::make_shared<const dbc::CollisionChecker>(
      coarse_costs(map, params, &z), dbc::FootprintParams{}.make(), lethal_only());
    HybridAStar planner(checker);
    return planner.plan(start, goal);
  };
  const dbc::Grid costs = coarse_costs(map, {}, &zones);
  EXPECT_EQ(costs.at(60, 40), 100);
  EXPECT_GT(costs.at(47, 40), 0);  // inflated next to the street
  EXPECT_LT(costs.at(47, 40), 100);
  EXPECT_EQ(plan(zones, {}).error, PlanError::kNoPath);

  // A marked crosswalk (4), 4 m wide, away from the straight line: the route takes it.
  for (int y = 16; y < 32; ++y) {
    for (int x = 48; x < 72; ++x) {
      zones.set(x, y, 4);
    }
  }
  const auto across = plan(zones, {});
  ASSERT_EQ(across.error, PlanError::kNone);
  for (const auto & sample : across.path.sample(0.05)) {
    const auto cell = zones.world_to_cell(sample.pose.x, sample.pose.y);
    EXPECT_NE(zones.at(cell.x, cell.y), 2) << sample.pose.x << " " << sample.pose.y;
  }

  // An allowed set with streets: the street is no obstacle any more.
  delivery_bot_costmap::CostmapParams streets;
  streets.zones_allowed = {2, 3};
  EXPECT_EQ(coarse_costs(map, streets, &zones).at(60, 60), 0);
  const dbc::Grid coarser(120, 80, 0.5, 0.0, 0.0, std::int8_t{3});
  EXPECT_THROW(static_cast<void>(coarse_costs(map, {}, &coarser)), std::invalid_argument);
}
