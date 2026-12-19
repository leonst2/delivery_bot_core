// Paths keep a soft clearance from forbidden zones (delivery_bot_core#85): the costmap's zone clearance band makes
// the planner (search and smoothing) keep the padded footprint off zone borders where there is room, while narrow
// sidewalks and crosswalks stay plannable.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "delivery_bot_collision/collision_checker.hpp"
#include "delivery_bot_collision/footprint.hpp"
#include "delivery_bot_collision/grid.hpp"
#include "delivery_bot_costmap/costmap2d.hpp"
#include "delivery_bot_geometry/se2.hpp"
#include "delivery_bot_planner/hybrid_astar.hpp"
#include "delivery_bot_planner/resample.hpp"
#include "delivery_bot_planner/smoothing.hpp"

namespace dbc = delivery_bot_collision;
namespace dbcm = delivery_bot_costmap;
namespace dbg = delivery_bot_geometry;
namespace dbp = delivery_bot_planner;

namespace
{

constexpr double kRes = 0.05;  // m, as the city map
constexpr std::int8_t kStreet = 2;
constexpr std::int8_t kSidewalk = 3;
constexpr std::int8_t kCrosswalk = 4;

/// A zone grid of `width` x `height` m: `zone(x, y)` gives the code of the cell centred at (x, y).
dbc::Grid zone_grid(double width, double height, const std::function<std::int8_t(double, double)> & zone)
{
  dbc::Grid zones(
    static_cast<int>(std::lround(width / kRes)), static_cast<int>(std::lround(height / kRes)), kRes, 0.0, 0.0,
    std::int8_t{0});
  for (int y = 0; y < zones.height(); ++y) {
    for (int x = 0; x < zones.width(); ++x) {
      const auto c = zones.cell_center(x, y);
      zones.set(x, y, zone(c.x(), c.y()));
    }
  }
  return zones;
}

struct Planned
{
  dbp::PlanResult result;
  dbg::Path path;  // smoothed, as the node returns it
};

/// Plans on the costmap of a free map with `zones` (zone clearance band per `params`), like the node: obstacles are
/// lethal cells only (common.yaml's occupied_threshold 100), smoothed afterwards.
Planned plan_on(const dbc::Grid & zones, const dbcm::CostmapParams & params, const dbg::Pose2 & a, const dbg::Pose2 & b)
{
  const dbc::Grid map(zones.width(), zones.height(), kRes, 0.0, 0.0, std::int8_t{0});
  dbcm::Costmap2D costmap(params);
  costmap.set_static_map(map, &zones);
  dbc::CheckerParams checker_params;
  checker_params.rule.occupied_threshold = 100;
  const auto checker = std::make_shared<const dbc::CollisionChecker>(
    costmap.static_costs(), dbc::FootprintParams{}.make(), checker_params);
  dbp::HybridAStar planner(checker);
  Planned out;
  out.result = planner.plan(a, b);
  if (out.result.error == dbp::PlanError::kNone) {
    out.path = dbp::smooth(planner, out.result.path);
  }
  return out;
}

/// The smallest distance (m) from the padded footprint to a forbidden zone cell (cell squares) along the path.
double zone_clearance(const dbg::Path & path, const dbc::Grid & zones, const std::vector<int> & allowed)
{
  const dbc::FootprintParams fp;
  const double x0 = fp.x_min - fp.padding;
  const double x1 = fp.x_max + fp.padding;
  const double y0 = fp.y_min - fp.padding;
  const double y1 = fp.y_max + fp.padding;
  std::vector<Eigen::Vector2d> forbidden;
  for (int y = 0; y < zones.height(); ++y) {
    for (int x = 0; x < zones.width(); ++x) {
      const int code = static_cast<std::uint8_t>(zones.at(x, y));  // codes are 0 ... 100
      if (code != 0 && std::find(allowed.begin(), allowed.end(), code) == allowed.end()) {
        forbidden.push_back(zones.cell_center(x, y));
      }
    }
  }
  double clearance = std::numeric_limits<double>::infinity();
  for (const auto & sample : dbp::resample(path, kRes)) {
    const dbg::Pose2 & p = sample.pose;
    const double c = std::cos(p.yaw);
    const double s = std::sin(p.yaw);
    for (const auto & cell : forbidden) {
      const double dx = cell.x() - p.x;
      const double dy = cell.y() - p.y;
      if (std::abs(dx) > 2.0 || std::abs(dy) > 2.0) {
        continue;
      }
      const double lx = c * dx + s * dy;
      const double ly = -s * dx + c * dy;
      const double ex = std::max({x0 - lx, lx - x1, 0.0});
      const double ey = std::max({y0 - ly, ly - y1, 0.0});
      clearance = std::min(clearance, std::hypot(ex, ey) - kRes / 2.0);  // to the cell's edge, about
    }
  }
  return std::max(clearance, 0.0);
}

dbcm::CostmapParams without_band()
{
  dbcm::CostmapParams params;
  params.zone_clearance.cost = 0;
  return params;
}

}  // namespace

TEST(ZoneClearance, CurvedTwoMetreSidewalkIsDrivenAwayFromItsBorders)
{
  // A 2 m sidewalk between streets that bends by 1.1 m over 30 m (an arc of radius 100 m), like the footpaths in
  // the city. The straight chord doesn't fit, so without the band the smoothed path hugs the inner border.
  const double radius = 100.0;
  const Eigen::Vector2d centre{15.0, 4.0 - radius};
  const auto zones = zone_grid(30.0, 7.0, [&](double x, double y) {
    const double r = (Eigen::Vector2d{x, y} - centre).norm();
    return std::abs(r - radius) <= 1.0 ? kSidewalk : kStreet;
  });
  const auto on_centreline = [&](double x) {
    const double dx = x - centre.x();
    const double y = centre.y() + std::sqrt(radius * radius - dx * dx);
    return dbg::Pose2{x, y, std::atan2(-dx, y - centre.y())};
  };
  const dbg::Pose2 a = on_centreline(1.5);
  const dbg::Pose2 b = on_centreline(28.5);
  const dbcm::CostmapParams with_band;
  const std::vector<int> & allowed = with_band.zones_allowed;

  const auto before = plan_on(zones, without_band(), a, b);
  const auto after = plan_on(zones, with_band, a, b);
  ASSERT_EQ(before.result.error, dbp::PlanError::kNone);
  ASSERT_EQ(after.result.error, dbp::PlanError::kNone);
  const double clearance_before = zone_clearance(before.path, zones, allowed);
  const double clearance_after = zone_clearance(after.path, zones, allowed);
  RecordProperty("clearance_before", std::to_string(clearance_before));
  RecordProperty("clearance_after", std::to_string(clearance_after));
  std::printf(
    "curved 2 m sidewalk: zone clearance %.3f m without the band, %.3f m with it\n", clearance_before, clearance_after);
  // Centred, the padded footprint (0.64 m wide) has 0.68 m on each side.
  EXPECT_GE(clearance_after, 0.15);
  EXPECT_GT(clearance_after, clearance_before + 0.05);
}

TEST(ZoneClearance, StraightTwoMetreCorridorIsPlannedThroughItsMiddle)
{
  // A 2 m sidewalk between two street strips; start and goal near opposite borders (0.15 m clearance each).
  const auto zones =
    zone_grid(25.0, 6.0, [](double, double y) { return std::abs(y - 3.0) <= 1.0 ? kSidewalk : kStreet; });
  const dbg::Pose2 a{1.0, 3.0 + 0.53, 0.0};
  const dbg::Pose2 b{24.0, 3.0 - 0.53, 0.0};
  const dbcm::CostmapParams params;
  const auto planned = plan_on(zones, params, a, b);
  ASSERT_EQ(planned.result.error, dbp::PlanError::kNone);
  // Away from the ends the path keeps to the middle third of the corridor.
  for (const auto & sample : dbp::resample(planned.path, 0.25)) {
    if (sample.pose.x > 8.0 && sample.pose.x < 17.0) {
      EXPECT_LE(std::abs(sample.pose.y - 3.0), 0.35) << "at x " << sample.pose.x;
    }
  }
  EXPECT_GT(zone_clearance(planned.path, zones, params.zones_allowed), 0.1);
}

TEST(ZoneClearance, ThreeMetreCrosswalkIsStillPlanned)
{
  // Two sidewalks (y < 2 and y > 10) across an 8 m street; the only way over is a 3 m marked crosswalk.
  const auto zones = zone_grid(20.0, 12.0, [](double x, double y) {
    if (y < 2.0 || y > 10.0) {
      return kSidewalk;
    }
    return std::abs(x - 10.0) <= 1.5 ? kCrosswalk : kStreet;
  });
  const dbg::Pose2 a{10.0, 0.8, M_PI / 2.0};
  const dbg::Pose2 b{10.0, 11.2, M_PI / 2.0};
  const dbcm::CostmapParams params;
  const auto planned = plan_on(zones, params, a, b);
  ASSERT_EQ(planned.result.error, dbp::PlanError::kNone);
  EXPECT_GT(zone_clearance(planned.path, zones, params.zones_allowed), 0.3);
}

TEST(ZoneClearance, PassageNarrowerThanTheBandStaysPlannable)
{
  // A 0.9 m gap (0.13 m on each side of the padded footprint): the band covers all of it, but it is never lethal.
  const auto zones = zone_grid(16.0, 6.0, [](double x, double y) {
    return x < 6.0 || x > 10.0 || std::abs(y - 3.0) <= 0.45 ? kSidewalk : kStreet;
  });
  const dbg::Pose2 a{2.0, 3.0, 0.0};
  const dbg::Pose2 b{14.0, 3.0, 0.0};
  const dbcm::CostmapParams params;
  const auto planned = plan_on(zones, params, a, b);
  ASSERT_EQ(planned.result.error, dbp::PlanError::kNone);
  EXPECT_GT(zone_clearance(planned.path, zones, params.zones_allowed), 0.0);
}
