#include "delivery_bot_costmap/costmap2d.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

#include "delivery_bot_collision/distance_field.hpp"

namespace delivery_bot_costmap
{

namespace dbc = delivery_bot_collision;

namespace
{

struct CellBox
{
  int x0{0};
  int y0{0};
  int x1{-1};  // inclusive
  int y1{-1};

  [[nodiscard]] bool empty() const { return x1 < x0 || y1 < y0; }
  void add(const Grid & grid, double wx0, double wy0, double wx1, double wy1)
  {
    const auto a = grid.world_to_cell(wx0, wy0);
    const auto b = grid.world_to_cell(wx1, wy1);
    if (empty()) {
      *this = {a.x, a.y, b.x, b.y};
      return;
    }
    x0 = std::min(x0, a.x);
    y0 = std::min(y0, a.y);
    x1 = std::max(x1, b.x);
    y1 = std::max(y1, b.y);
  }
  void grow_and_clip(int cells, const Grid & grid)
  {
    x0 = std::max(x0 - cells, 0);
    y0 = std::max(y0 - cells, 0);
    x1 = std::min(x1 + cells, grid.width() - 1);
    y1 = std::min(y1 + cells, grid.height() - 1);
  }
};

}  // namespace

dbc::InflationParams CostmapParams::inflation() const
{
  dbc::InflationParams p;
  p.inscribed_radius = 0.0;
  p.inflation_radius = inflation_radius;
  p.decay = inflation_decay;
  return p;
}

void CostmapParams::validate() const
{
  if (occupied_threshold < 1 || occupied_threshold > 100) {
    throw std::invalid_argument("CostmapParams: occupied_threshold must be in 1 ... 100");
  }
  inflation().validate();
  prediction.validate();
  zone_clearance.validate();
  for (const int code : zones_allowed) {
    if (code < 0 || code > 100) {
      throw std::invalid_argument("CostmapParams: zone codes must be in 0 ... 100");
    }
  }
}

std::vector<std::int8_t> inflate_lethal(const Grid & obstacles, const dbc::InflationParams & params)
{
  std::vector<std::int8_t> mask(obstacles.data().size());
  std::transform(obstacles.data().begin(), obstacles.data().end(), mask.begin(), [](std::int8_t value) {
    return value == kLethal ? kLethal : kFree;
  });
  const Grid grid(
    obstacles.width(), obstacles.height(), obstacles.resolution(), obstacles.origin_x(), obstacles.origin_y(),
    std::move(mask));
  dbc::OccupancyRule rule;
  rule.occupied_threshold = kLethal;
  rule.unknown = dbc::UnknownPolicy::kFree;  // a region border is no wall
  return dbc::inflate(grid, dbc::compute_distance_field(grid, rule), params);
}

Grid window(const Grid & grid, double center_x, double center_y, double size)
{
  const int n = std::max(1, static_cast<int>(std::lround(size / grid.resolution())));
  const auto center = grid.world_to_cell(center_x, center_y);
  const int x0 = center.x - n / 2;
  const int y0 = center.y - n / 2;
  Grid out(
    n, n, grid.resolution(), grid.origin_x() + x0 * grid.resolution(), grid.origin_y() + y0 * grid.resolution(),
    kUnknown);
  for (int y = 0; y < n; ++y) {
    for (int x = 0; x < n; ++x) {
      if (grid.contains(x0 + x, y0 + y)) {
        out.set(x, y, grid.at(x0 + x, y0 + y));
      }
    }
  }
  return out;
}

Costmap2D::Costmap2D(CostmapParams params)
: params_(std::move(params))
{
  params_.validate();
}

void Costmap2D::set_static_map(const Grid & map, const Grid * zones)
{
  Grid costs = static_layer(map, params_.occupied_threshold);
  if (zones != nullptr) {
    apply_zones(costs, *zones, params_.zones_allowed);
  }
  const auto inflated = inflate_lethal(costs, params_.inflation());
  for (int y = 0; y < costs.height(); ++y) {
    for (int x = 0; x < costs.width(); ++x) {
      const std::int8_t c = inflated[costs.index(x, y)];
      if (c > 0) {
        costs.set(x, y, max_cost(costs.at(x, y), c));
      }
    }
  }
  if (zones != nullptr) {
    apply_zone_clearance(costs, *zones, params_.zones_allowed, params_.zone_clearance);
  }
  static_costs_ = std::move(costs);
  master_ = static_costs_;
  has_map_ = true;
}

void Costmap2D::update(const Grid * observation, const std::vector<Track> & tracks)
{
  if (!has_map_) {
    throw std::logic_error("Costmap2D::update without a static map");
  }
  master_ = static_costs_;

  // The cells new obstacles can occupy, grown by the inflation radius: inflation outside it is unchanged.
  CellBox box;
  if (observation != nullptr) {
    box.add(
      master_, observation->origin_x(), observation->origin_y(),
      observation->origin_x() + observation->width() * observation->resolution(),
      observation->origin_y() + observation->height() * observation->resolution());
  }
  for (const Track & track : tracks) {
    const double r = lethal_radius(track, params_.prediction);
    if (track.position.allFinite() && std::isfinite(r)) {
      box.add(master_, track.position.x() - r, track.position.y() - r, track.position.x() + r, track.position.y() + r);
    }
  }
  if (!box.empty()) {
    box.grow_and_clip(static_cast<int>(std::ceil(params_.inflation_radius / master_.resolution())) + 1, master_);
  }
  if (!box.empty()) {
    const double res = master_.resolution();
    Grid region(
      box.x1 - box.x0 + 1, box.y1 - box.y0 + 1, res, master_.origin_x() + box.x0 * res,
      master_.origin_y() + box.y0 * res, kFree);
    if (observation != nullptr) {
      apply_observation(region, *observation, params_.occupied_threshold);
    }
    apply_track_discs(region, tracks, params_.prediction);
    const auto inflated = inflate_lethal(region, params_.inflation());
    for (int y = 0; y < region.height(); ++y) {
      for (int x = 0; x < region.width(); ++x) {
        const std::int8_t c = inflated[region.index(x, y)];
        if (c > 0) {
          master_.set(box.x0 + x, box.y0 + y, max_cost(master_.at(box.x0 + x, box.y0 + y), c));
        }
      }
    }
  }
  if (observation != nullptr) {
    apply_observation(master_, *observation, params_.occupied_threshold);
  }
  apply_track_discs(master_, tracks, params_.prediction);
  apply_track_corridors(master_, tracks, params_.prediction);
}

}  // namespace delivery_bot_costmap
