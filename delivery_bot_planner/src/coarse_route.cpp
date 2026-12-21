#include "delivery_bot_planner/coarse_route.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "delivery_bot_collision/distance_field.hpp"

namespace delivery_bot_planner
{

namespace dbc = delivery_bot_collision;

namespace
{

constexpr double kNestTolerance = 1e-6;  // in cells
constexpr std::int8_t kLethal = 100;

bool whole(double value) { return std::abs(value - std::round(value)) < kNestTolerance; }

// The coarse cells overlay() replaces: [x0, x1) x [y0, y1), clipped to the coarse grid (empty if it doesn't nest).
struct CellRect
{
  int x0{0};
  int y0{0};
  int x1{0};
  int y1{0};
  [[nodiscard]] bool empty() const { return x1 <= x0 || y1 <= y0; }
};

CellRect overlaid_cells(const dbc::Grid & coarse, const dbc::Grid & fine)
{
  CellRect rect;
  if (!nests(coarse, fine)) {
    return rect;
  }
  const int k = static_cast<int>(std::lround(coarse.resolution() / fine.resolution()));
  const int x0 = static_cast<int>(std::lround((fine.origin_x() - coarse.origin_x()) / coarse.resolution()));
  const int y0 = static_cast<int>(std::lround((fine.origin_y() - coarse.origin_y()) / coarse.resolution()));
  rect.x0 = std::max(x0, 0);
  rect.y0 = std::max(y0, 0);
  rect.x1 = std::min(x0 + fine.width() / k, coarse.width());
  rect.y1 = std::min(y0 + fine.height() / k, coarse.height());
  return rect;
}

std::vector<double> capped(std::vector<double> distances, double cap)
{
  for (double & d : distances) {
    d = std::min(d, cap);
  }
  return distances;
}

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

double coarse_distance_cap(const dbc::Footprint & footprint, const dbc::CheckerParams & params, double resolution)
{
  // Every cover circle lies inside the circumscribed circle of its footprint, padded by at most sweep_step / 2
  // (times sqrt(2) at a mitred corner); the fast path adds a cell diagonal of slack. One more diagonal of margin.
  return footprint.circumscribed_radius() + params.sweep_step + 2.0 * std::sqrt(2.0) * resolution;
}

dbc::CollisionChecker coarse_checker(
  dbc::Grid costs, dbc::Footprint footprint, const dbc::CheckerParams & params, double cap)
{
  const dbc::DistanceField exact = dbc::compute_distance_field(costs, params.rule);
  dbc::DistanceField field(
    exact.width(), exact.height(), exact.resolution(), exact.origin_x(), exact.origin_y(), capped(exact.data(), cap));
  return {std::move(costs), std::move(field), std::move(footprint), params};
}

dbc::CollisionChecker overlay_checker(const dbc::CollisionChecker & coarse, const dbc::Grid & fine, double cap)
{
  dbc::Grid grid = overlay(coarse.grid(), fine);
  const dbc::DistanceField & base = coarse.distance_field();
  std::vector<double> distances = base.data();
  const CellRect window = overlaid_cells(grid, fine);
  if (!window.empty()) {
    // A cell farther than cap from every overlaid cell keeps its distance: an obstacle the overlay removed or added
    // is farther away than cap, so its capped distance doesn't change. The cells within cap (`patch`) are recomputed
    // on a crop that holds every cell within cap of them, so a capped distance there is exact too; with unknown
    // lethal, the crop's own border ring is farther than cap from them as well, except where it is the map's border.
    const int margin = static_cast<int>(std::ceil(cap / grid.resolution())) + 1;
    const auto grow = [&grid](const CellRect & r, int m) {
      return CellRect{
        std::max(r.x0 - m, 0), std::max(r.y0 - m, 0), std::min(r.x1 + m, grid.width()),
        std::min(r.y1 + m, grid.height())};
    };
    const CellRect patch = grow(window, margin);
    const CellRect crop = grow(patch, margin);
    const int cw = crop.x1 - crop.x0;
    const int ch = crop.y1 - crop.y0;
    std::vector<std::int8_t> cells(static_cast<std::size_t>(cw) * static_cast<std::size_t>(ch));
    for (int y = 0; y < ch; ++y) {
      for (int x = 0; x < cw; ++x) {
        cells[static_cast<std::size_t>(y) * static_cast<std::size_t>(cw) + static_cast<std::size_t>(x)] =
          grid.at(crop.x0 + x, crop.y0 + y);
      }
    }
    const dbc::Grid part(
      cw, ch, grid.resolution(), grid.origin_x() + crop.x0 * grid.resolution(),
      grid.origin_y() + crop.y0 * grid.resolution(), std::move(cells));
    const dbc::DistanceField local = dbc::compute_distance_field(part, coarse.params().rule);
    for (int y = patch.y0; y < patch.y1; ++y) {
      for (int x = patch.x0; x < patch.x1; ++x) {
        distances[grid.index(x, y)] = std::min(local.at(x - crop.x0, y - crop.y0), cap);
      }
    }
  }
  dbc::DistanceField field(
    base.width(), base.height(), base.resolution(), base.origin_x(), base.origin_y(), std::move(distances));
  return {std::move(grid), std::move(field), coarse.footprint(), coarse.params()};
}

}  // namespace delivery_bot_planner
