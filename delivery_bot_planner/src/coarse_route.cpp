#include "delivery_bot_planner/coarse_route.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace delivery_bot_planner
{

namespace dbc = delivery_bot_collision;

namespace
{

constexpr double kNestTolerance = 1e-6;  // in cells
constexpr std::int8_t kLethal = 100;

bool whole(double value) { return std::abs(value - std::round(value)) < kNestTolerance; }

}  // namespace

dbc::Grid coarse_costs(
  const dbc::Grid & coarse_map, const delivery_bot_costmap::CostmapParams & params, const dbc::Grid * zones)
{
  delivery_bot_costmap::Costmap2D costmap(params);
  costmap.set_static_map(coarse_map, zones);
  return costmap.static_costs();
}

bool nests(const dbc::Grid & coarse, const dbc::Grid & fine)
{
  if (coarse.width() == 0 || fine.width() == 0 || fine.resolution() > coarse.resolution()) {
    return false;
  }
  return whole(coarse.resolution() / fine.resolution()) &&
         whole((fine.origin_x() - coarse.origin_x()) / coarse.resolution()) &&
         whole((fine.origin_y() - coarse.origin_y()) / coarse.resolution());
}

dbc::Grid overlay(const dbc::Grid & coarse, const dbc::Grid & fine)
{
  dbc::Grid out = coarse;
  if (!nests(coarse, fine)) {
    return out;
  }
  const int k = static_cast<int>(std::lround(coarse.resolution() / fine.resolution()));
  // The coarse cell the fine grid's first cell lies in, and how many coarse cells the fine grid covers fully.
  const int x0 = static_cast<int>(std::lround((fine.origin_x() - coarse.origin_x()) / coarse.resolution()));
  const int y0 = static_cast<int>(std::lround((fine.origin_y() - coarse.origin_y()) / coarse.resolution()));
  const int nx = fine.width() / k;
  const int ny = fine.height() / k;
  for (int cy = std::max(0, -y0); cy < ny && y0 + cy < coarse.height(); ++cy) {
    for (int cx = std::max(0, -x0); cx < nx && x0 + cx < coarse.width(); ++cx) {
      std::int8_t highest = -1;
      bool unknown = false;
      for (int fy = cy * k; fy < (cy + 1) * k; ++fy) {
        for (int fx = cx * k; fx < (cx + 1) * k; ++fx) {
          const std::int8_t v = fine.at(fx, fy);  // -1 unknown, else 0..100
          unknown = unknown || v < 0;
          highest = std::max(highest, v);
        }
      }
      std::int8_t value = highest;
      if (highest >= kLethal) {
        value = kLethal;
      } else if (unknown) {
        value = -1;
      }
      out.set(x0 + cx, y0 + cy, value);
    }
  }
  return out;
}

}  // namespace delivery_bot_planner
