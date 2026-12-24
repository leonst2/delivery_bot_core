// Routes on a chunked map (delivery_bot_core#73): coarse costs, the fine window overlay, and long routes on the
// Augsburg coarse map.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_collision/distance_field.hpp"
#include "delivery_bot_collision/footprint.hpp"
#include "delivery_bot_collision/grid.hpp"
#include "delivery_bot_planner/coarse_route.hpp"
#include "delivery_bot_planner/hybrid_astar.hpp"
#include "delivery_bot_planner/route_guide.hpp"

namespace dbc = delivery_bot_collision;
namespace dbg = delivery_bot_geometry;
using delivery_bot_planner::coarse_checker;
using delivery_bot_planner::coarse_costs;
using delivery_bot_planner::coarse_distance_cap;
using delivery_bot_planner::HybridAStar;
using delivery_bot_planner::nests;
using delivery_bot_planner::overlay;
using delivery_bot_planner::overlay_checker;
using delivery_bot_planner::PlanError;

namespace
{

// A coarse map PGM at 0.25 m, image row 0 = highest y: occupancy (0 occupied, 254 free, else unknown), or with
// `raw` the pixel values themselves (a zone layer). nullopt if the file is missing or not a binary 8-bit PGM.
std::optional<dbc::Grid> load_coarse(const std::string & path, double origin_x, double origin_y, bool raw = false)
{
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    return std::nullopt;
  }
  std::string magic;
  int width = 0;
  int height = 0;
  int maximum = 0;
  file >> magic >> width >> height >> maximum;
  file.get();
  std::vector<char> data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  if (magic != "P5" || maximum != 255 || data.size() != static_cast<std::size_t>(width) * height) {
    return std::nullopt;
  }
  dbc::Grid grid(width, height, 0.25, origin_x, origin_y, std::int8_t{-1});
  for (int row = 0; row < height; ++row) {
    for (int x = 0; x < width; ++x) {
      const auto pixel = static_cast<unsigned char>(data[static_cast<std::size_t>(row) * width + x]);
      std::int8_t value = -1;
      if (raw) {
        value = static_cast<std::int8_t>(pixel);
      } else if (pixel == 0) {
        value = 100;
      } else if (pixel == 254) {
        value = 0;
      }
      grid.set(x, height - 1 - row, value);
    }
  }
  return grid;
}

// The Augsburg coarse map: 2800 x 1200 cells at 0.25 m, origin (-350, -150).
std::optional<dbc::Grid> augsburg_coarse() { return load_coarse(AUGSBURG_COARSE_PGM, -350.0, -150.0); }

// A window of 0.05 m chunks (1000 x 1000 cells, 50 m) of a chunked map whose chunk (r, c) has its origin at
// (origin_x + 50 c, origin_y + 50 r): rows [row, row + n), cols [col, col + n). nullopt if a chunk is missing.
std::optional<dbc::Grid> load_window(
  const std::string & dir, double origin_x, double origin_y, int row, int col, int n, bool raw = false)
{
  dbc::Grid grid(1000 * n, 1000 * n, 0.05, origin_x + 50.0 * col, origin_y + 50.0 * row, std::int8_t{-1});
  for (int r = 0; r < n; ++r) {
    for (int c = 0; c < n; ++c) {
      std::array<char, 32> name{};
      std::snprintf(name.data(), name.size(), "/r%02d_c%02d.pgm", row + r, col + c);
      const auto chunk = load_coarse(dir + name.data(), 0.0, 0.0, raw);
      if (!chunk || chunk->width() != 1000 || chunk->height() != 1000) {
        return std::nullopt;
      }
      for (int y = 0; y < 1000; ++y) {
        for (int x = 0; x < 1000; ++x) {
          grid.set(1000 * c + x, 1000 * r + y, chunk->at(x, y));
        }
      }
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

// Cells whose checker distance differs from min(exact distance of `grid`, cap).
int capped_mismatches(const dbc::CollisionChecker & checker, const dbc::Grid & grid, double cap)
{
  const dbc::DistanceField exact = dbc::compute_distance_field(grid, checker.params().rule);
  int mismatches = 0;
  for (std::size_t i = 0; i < exact.data().size(); ++i) {
    mismatches += checker.distance_field().data()[i] == std::min(exact.data()[i], cap) ? 0 : 1;
  }
  return mismatches;
}

// The checker of a large coarse map is built once with capped distances; laying a window over it recomputes them only
// around the window, and must give exactly the capped distances of the whole overlaid grid (see coarse_route.hpp).
TEST(CoarseRoute, OverlayCheckerHasTheCappedDistancesOfTheOverlay)  // NOLINT(readability-function-cognitive-complexity)
{
  // 30 x 22.5 m at 0.25 m: scattered obstacles and unknown cells, soft costs elsewhere (a fixed pattern).
  dbc::Grid costs(120, 90, 0.25, -5.0, -2.5, std::int8_t{0});
  for (int y = 0; y < costs.height(); ++y) {
    for (int x = 0; x < costs.width(); ++x) {
      auto value = static_cast<std::int8_t>((x + 2 * y) % 60);
      if ((7 * x + 13 * y) % 41 == 0) {
        value = 100;
      } else if ((5 * x + 3 * y) % 53 == 0) {
        value = -1;
      }
      costs.set(x, y, value);
    }
  }
  const dbc::Footprint footprint = dbc::FootprintParams{}.make();
  for (const dbc::UnknownPolicy unknown : {dbc::UnknownPolicy::kLethal, dbc::UnknownPolicy::kFree}) {
    dbc::CheckerParams params;
    params.rule = {100, unknown};
    const double cap = coarse_distance_cap(footprint, params, costs.resolution());
    EXPECT_GT(cap, footprint.circumscribed_radius());
    const dbc::CollisionChecker coarse = coarse_checker(costs, footprint, params, cap);
    EXPECT_EQ(capped_mismatches(coarse, costs, cap), 0);
    // Windows of 5 x 4 m at 0.05 m: inside, on the lower-left border, partly and wholly outside the map.
    for (const auto & [ox, oy] :
         std::vector<std::pair<double, double>>{{5.0, 5.0}, {-5.0, -2.5}, {-6.0, -4.0}, {22.0, 17.0}, {40.0, 40.0}}) {
      dbc::Grid fine(100, 80, 0.05, ox, oy, std::int8_t{0});
      for (int x = 0; x < 90; ++x) {
        fine.set(x, 40, 100);  // a wall the coarse map doesn't have ...
      }
      for (int y = 0; y < 30; ++y) {
        fine.set(60, y, -1);  // ... and unknown cells
      }
      const dbc::Grid expected = overlay(costs, fine);
      const dbc::CollisionChecker out = overlay_checker(coarse, fine, cap);
      EXPECT_EQ(out.grid().data(), expected.data()) << "window at " << ox << ", " << oy;
      EXPECT_EQ(capped_mismatches(out, expected, cap), 0) << "window at " << ox << ", " << oy;
      // The route map reads the same costs and distances without a copy of the coarse map.
      const delivery_bot_planner::RouteMap route_map(coarse, fine, cap);
      int differ = 0;
      for (std::size_t i = 0; i < expected.data().size(); ++i) {
        differ +=
          route_map.cost(i) == out.grid().data()[i] && route_map.distance(i) == out.distance_field().data()[i] ? 0 : 1;
      }
      EXPECT_EQ(differ, 0) << "window at " << ox << ", " << oy;
    }
  }
}

// The run that timed out on augsburg_large (6000 x 4800 coarse cells): a 1.1 km goal from the north to the east. Every
// plan used to build the overlaid coarse checker anew, over a second for the distance field alone, so no plan fit the
// executive's 1 s limit. With the checker built once, the route map and the guided plan have to fit it (not asserted
// in CI, where shared runners are too slow to time; see test_benchmark.cpp).
TEST(CoarseRoute, GuidedPlanOnAugsburgLargeFitsTheTimeLimit)
{
  const std::string dir = AUGSBURG_LARGE_MAP_DIR;
  const auto map = load_coarse(dir + "/coarse.pgm", -750.0, -600.0);
  const auto zones = load_coarse(dir + "/zones/coarse.pgm", -750.0, -600.0, true);
  if (!map || !zones) {
    GTEST_SKIP() << "augsburg_large coarse map not found in " << dir;
  }
  delivery_bot_costmap::CostmapParams costmap;  // common.yaml
  costmap.zone_clearance.cost = 90;
  costmap.zone_clearance.full_distance = 0.5;
  costmap.zone_clearance.radius = 0.7;
  dbc::CheckerParams params;
  params.rule.occupied_threshold = 100;
  const dbc::Footprint footprint = dbc::FootprintParams{}.make();
  const auto t0 = std::chrono::steady_clock::now();
  const double cap = coarse_distance_cap(footprint, params, map->resolution());
  const dbc::CollisionChecker coarse = coarse_checker(coarse_costs(*map, costmap, &*zones), footprint, params, cap);
  std::printf(
    "coarse costs and checker (once per map): %.0f ms\n",
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());

  // A free 150 m window around the start, nested in the coarse cells.
  const auto window = std::make_shared<const dbc::CollisionChecker>(
    dbc::Grid(3000, 3000, 0.05, -83.0, 377.0, std::int8_t{0}), footprint, params);
  delivery_bot_planner::HybridAStar fine(window);
  const dbg::Pose2 start{-8.2, 452.3, -1.57};
  const dbg::Pose2 goal{668.7, -474.4, 0.0};
  const auto s0 = std::chrono::steady_clock::now();
  delivery_bot_planner::PlanLimits limits;
  const char * ci = std::getenv("CI");  // NOLINT(concurrency-mt-unsafe): read once, no thread changes the environment
  if (ci == nullptr) {
    limits.deadline = s0 + std::chrono::seconds(1);
  }
  const delivery_bot_planner::RouteMap route_map(coarse, window->grid(), cap);
  const double overlay_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s0).count();
  const delivery_bot_planner::GuidedPlan plan =
    delivery_bot_planner::plan_guided(fine, route_map, start, goal, delivery_bot_planner::RouteGuideParams{}, limits);
  const double total_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s0).count();
  std::printf(
    "route map %.0f ms, with the guided plan %.0f ms: error %d, %zu fine search(es)\n", overlay_ms, total_ms,
    static_cast<int>(plan.kinematic.error), plan.attempts);
  EXPECT_EQ(plan.kinematic.error, PlanError::kNone);
  EXPECT_FALSE(plan.route.empty());
}

// The run that timed out on augsburg_oldtown (8000 x 7200 coarse cells): a 1.35 km goal from the north-west to the
// south-east. Copying the overlaid coarse checker and a fresh route distance per cell took about 0.3 s each per plan,
// and under load the plan missed the executive's 1 s limit. With the route map and the kept workspace a plan costs
// in proportion to the window and the route: a re-plan has to fit a quarter of the limit (not asserted in CI).
TEST(CoarseRoute, GuidedPlanOnAugsburgOldtownFitsTheTimeLimit)
{
  const std::string dir = AUGSBURG_OLDTOWN_MAP_DIR;
  const auto map = load_coarse(dir + "/coarse.pgm", -1000.0, -900.0);
  const auto zones = load_coarse(dir + "/zones/coarse.pgm", -1000.0, -900.0, true);
  if (!map || !zones) {
    GTEST_SKIP() << "augsburg_oldtown coarse map not found in " << dir;
  }
  delivery_bot_costmap::CostmapParams costmap;  // common.yaml
  costmap.zone_clearance.cost = 90;
  costmap.zone_clearance.full_distance = 0.5;
  costmap.zone_clearance.radius = 0.7;
  dbc::CheckerParams params;
  params.rule.occupied_threshold = 100;
  const dbc::Footprint footprint = dbc::FootprintParams{}.make();
  const auto t0 = std::chrono::steady_clock::now();
  const double cap = coarse_distance_cap(footprint, params, map->resolution());
  const dbc::CollisionChecker coarse = coarse_checker(coarse_costs(*map, costmap, &*zones), footprint, params, cap);
  std::printf(
    "coarse costs and checker (once per map): %.0f ms\n",
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());

  // The costmap window of the failed run: chunks r26..r28 x c11..c13, 150 m at 0.05 m from (-450, 400), with the
  // static costs the costmap computes for /map.
  const auto fine_map = load_window(dir + "/chunks", -1000.0, -900.0, 26, 11, 3);
  const auto fine_zones = load_window(dir + "/zones/chunks", -1000.0, -900.0, 26, 11, 3, true);
  if (!fine_map || !fine_zones) {
    GTEST_FAIL() << "augsburg_oldtown chunks r26..r28 x c11..c13 missing in " << dir;
  }
  const auto window = std::make_shared<const dbc::CollisionChecker>(
    delivery_bot_planner::coarse_costs(*fine_map, costmap, &*fine_zones), footprint, params);
  delivery_bot_planner::HybridAStar fine(window);
  const dbg::Pose2 start{-372.1, 497.8, 0.1047};  // the robot's pose in the failed run
  const dbg::Pose2 goal{659.2, -394.3, 2.43};
  // As the node plans: the route map holds only the window's patch, and the route search keeps its workspace.
  delivery_bot_planner::RouteWorkspace workspace;
  const Eigen::Vector2d centre = fine.footprint_centre();
  delivery_bot_planner::Route2D route;
  for (int run = 0; run < 3; ++run) {  // the first run sizes the workspace, as the node's first plan on a map does
    const auto s0 = std::chrono::steady_clock::now();
    delivery_bot_planner::PlanLimits limits;
    const char * ci = std::getenv("CI");  // NOLINT(concurrency-mt-unsafe): read once, no thread changes the environment
    if (ci == nullptr && run > 0) {
      limits.deadline = s0 + std::chrono::milliseconds(250);  // a quarter of the executive's limit
    }
    const delivery_bot_planner::RouteMap route_map(coarse, window->grid(), cap);
    const double overlay_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s0).count();
    const auto r0 = std::chrono::steady_clock::now();
    route = delivery_bot_planner::route_2d(
      route_map, start.transform(centre), goal.transform(centre), route_map.footprint().inscribed_radius(),
      fine.params().cost_weight, {}, &workspace);
    const double route_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - r0).count();
    const delivery_bot_planner::GuidedPlan plan = delivery_bot_planner::plan_guided(
      fine, route_map, start, goal, delivery_bot_planner::RouteGuideParams{}, limits, {}, &workspace);
    const double total_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s0).count();
    std::printf(
      "run %d: route map %.0f ms, route_2d alone %.0f ms (%.0f m), all with the guided plan %.0f ms: error %d, %zu "
      "fine search(es)\n",
      run, overlay_ms, route_ms, route.length(), total_ms, static_cast<int>(plan.kinematic.error), plan.attempts);
    EXPECT_EQ(plan.kinematic.error, PlanError::kNone);
    EXPECT_FALSE(plan.route.empty());
  }
  EXPECT_FALSE(route.points.empty());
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
