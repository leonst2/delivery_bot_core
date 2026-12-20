#include "delivery_bot_costmap/layers.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>

#include "delivery_bot_collision/distance_field.hpp"

namespace delivery_bot_costmap
{

namespace
{

// Visits every in-map cell that overlaps the world rectangle [lo, hi].
template<typename Visit>
void for_cells_around(const Grid & grid, const Eigen::Vector2d & lo, const Eigen::Vector2d & hi, Visit && visit)
{
  const auto a = grid.world_to_cell(lo.x(), lo.y());
  const auto b = grid.world_to_cell(hi.x(), hi.y());
  const int x0 = std::max(a.x, 0);
  const int y0 = std::max(a.y, 0);
  const int x1 = std::min(b.x, grid.width() - 1);
  const int y1 = std::min(b.y, grid.height() - 1);
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      visit(x, y);
    }
  }
}

bool finite(const Track & track)
{
  return track.position.allFinite() && track.predicted.allFinite() && std::isfinite(track.radius) &&
         std::isfinite(track.sigma_max) && std::isfinite(track.speed);
}

}  // namespace

void PredictionParams::validate() const
{
  if (cost_end < 1 || cost_end > cost_start || cost_start > 99) {
    throw std::invalid_argument("PredictionParams: need 1 <= cost_end <= cost_start <= 99");
  }
  if (!(k_sigma >= 0.0) || !std::isfinite(k_sigma) || !(stationary_speed >= 0.0)) {
    throw std::invalid_argument("PredictionParams: need k_sigma >= 0 and stationary_speed >= 0");
  }
}

Grid static_layer(const Grid & map, int occupied_threshold)
{
  std::vector<std::int8_t> data(map.data().size());
  std::transform(map.data().begin(), map.data().end(), data.begin(), [occupied_threshold](std::int8_t value) {
    return classify(value, occupied_threshold);
  });
  return {map.width(), map.height(), map.resolution(), map.origin_x(), map.origin_y(), std::move(data)};
}

bool same_geometry(const Grid & a, const Grid & b)
{
  constexpr double kTolerance = 1e-6;
  return a.width() == b.width() && a.height() == b.height() &&
         std::abs(a.resolution() - b.resolution()) <= kTolerance &&
         std::abs(a.origin_x() - b.origin_x()) <= kTolerance && std::abs(a.origin_y() - b.origin_y()) <= kTolerance;
}

void apply_zones(Grid & costs, const Grid & zones, const std::vector<int> & allowed)
{
  if (!same_geometry(costs, zones)) {
    throw std::invalid_argument("apply_zones: the zone grid must have the map's geometry");
  }
  // One flag per possible cell value (-128 ... 127): forbidden codes. 0 (no data) and invalid values stay allowed.
  std::array<bool, 256> forbidden{};
  for (int code = kZoneNoData + 1; code <= 100; ++code) {
    forbidden[static_cast<std::uint8_t>(code)] = std::find(allowed.begin(), allowed.end(), code) == allowed.end();
  }
  const auto & codes = zones.data();
  for (int y = 0; y < costs.height(); ++y) {
    for (int x = 0; x < costs.width(); ++x) {
      if (forbidden[static_cast<std::uint8_t>(codes[costs.index(x, y)])]) {
        costs.set(x, y, kLethal);
      }
    }
  }
}

void ZoneClearanceParams::validate() const
{
  if (cost < 0 || cost > 99) {
    throw std::invalid_argument("ZoneClearanceParams: cost must be in 0 ... 99");
  }
  if (!(full_distance >= 0.0) || !(radius > full_distance) || !std::isfinite(radius)) {
    throw std::invalid_argument("ZoneClearanceParams: need 0 <= full_distance < radius");
  }
}

std::int8_t zone_clearance_cost(double distance, const ZoneClearanceParams & params)
{
  if (distance >= params.radius) {
    return kFree;
  }
  if (distance <= params.full_distance) {
    return static_cast<std::int8_t>(params.cost);
  }
  const double scaled = params.cost * (params.radius - distance) / (params.radius - params.full_distance);
  return static_cast<std::int8_t>(std::ceil(scaled));
}

void apply_zone_clearance(
  Grid & costs, const Grid & zones, const std::vector<int> & allowed, const ZoneClearanceParams & params)
{
  if (!same_geometry(costs, zones)) {
    throw std::invalid_argument("apply_zone_clearance: the zone grid must have the map's geometry");
  }
  if (params.cost <= 0) {
    return;
  }
  Grid forbidden(costs.width(), costs.height(), costs.resolution(), costs.origin_x(), costs.origin_y(), kFree);
  apply_zones(forbidden, zones, allowed);
  delivery_bot_collision::OccupancyRule rule;
  rule.occupied_threshold = kLethal;
  rule.unknown = delivery_bot_collision::UnknownPolicy::kFree;  // the map edge is no zone border
  const auto field = delivery_bot_collision::compute_distance_field(forbidden, rule);
  for (int y = 0; y < costs.height(); ++y) {
    for (int x = 0; x < costs.width(); ++x) {
      const std::int8_t c = zone_clearance_cost(field.at(x, y), params);
      if (c > 0) {
        costs.set(x, y, max_cost(costs.at(x, y), c));
      }
    }
  }
}

void apply_observation(Grid & master, const Grid & observation, int occupied_threshold)
{
  if (observation.resolution() <= master.resolution() * (1.0 + 1e-6)) {
    // Observation as fine as the master (or finer): every observed cell lands in the master cell holding its centre.
    for (int y = 0; y < observation.height(); ++y) {
      for (int x = 0; x < observation.width(); ++x) {
        const auto center = observation.cell_center(x, y);
        const auto cell = master.world_to_cell(center.x(), center.y());
        if (master.contains(cell.x, cell.y)) {
          master.set(
            cell.x, cell.y, max_cost(master.at(cell.x, cell.y), classify(observation.at(x, y), occupied_threshold)));
        }
      }
    }
    return;
  }
  // Coarser observation: every master cell inside it samples the observed cell at its centre.
  const Eigen::Vector2d lo(observation.origin_x(), observation.origin_y());
  const Eigen::Vector2d hi(
    observation.origin_x() + observation.width() * observation.resolution(),
    observation.origin_y() + observation.height() * observation.resolution());
  for_cells_around(master, lo, hi, [&](int x, int y) {
    const auto center = master.cell_center(x, y);
    const auto cell = observation.world_to_cell(center.x(), center.y());
    if (observation.contains(cell.x, cell.y)) {
      master.set(x, y, max_cost(master.at(x, y), classify(observation.at(cell.x, cell.y), occupied_threshold)));
    }
  });
}

double lethal_radius(const Track & track, const PredictionParams & params)
{
  return std::max(0.0, track.radius) + params.k_sigma * std::max(0.0, track.sigma_max);
}

void apply_track_discs(Grid & master, const std::vector<Track> & tracks, const PredictionParams & params)
{
  for (const Track & track : tracks) {
    if (!finite(track)) {
      continue;
    }
    const double r = lethal_radius(track, params);
    const Eigen::Vector2d extent(r, r);
    for_cells_around(master, track.position - extent, track.position + extent, [&](int x, int y) {
      if ((master.cell_center(x, y) - track.position).norm() <= r) {
        master.set(x, y, kLethal);
      }
    });
    const auto cell = master.world_to_cell(track.position.x(), track.position.y());
    if (master.contains(cell.x, cell.y)) {
      master.set(cell.x, cell.y, kLethal);
    }
  }
}

void apply_track_corridors(Grid & master, const std::vector<Track> & tracks, const PredictionParams & params)
{
  for (const Track & track : tracks) {
    const Eigen::Vector2d along = track.predicted - track.position;
    const double length_sq = along.squaredNorm();
    if (!finite(track) || track.speed < params.stationary_speed || length_sq <= 0.0) {
      continue;
    }
    const double r = lethal_radius(track, params);
    const Eigen::Vector2d lo = track.position.cwiseMin(track.predicted) - Eigen::Vector2d(r, r);
    const Eigen::Vector2d hi = track.position.cwiseMax(track.predicted) + Eigen::Vector2d(r, r);
    const double span = params.cost_start - params.cost_end;
    for_cells_around(master, lo, hi, [&](int x, int y) {
      const Eigen::Vector2d p = master.cell_center(x, y);
      const double s = std::clamp((p - track.position).dot(along) / length_sq, 0.0, 1.0);
      if ((p - (track.position + s * along)).norm() > r) {
        return;
      }
      const auto cost = static_cast<std::int8_t>(std::lround(params.cost_start - span * s));
      master.set(x, y, max_cost(master.at(x, y), cost));
    });
  }
}

void combine_max(Grid & master, const Grid & layer)
{
  if (master.width() != layer.width() || master.height() != layer.height()) {
    throw std::invalid_argument("combine_max: grids of different sizes");
  }
  for (int y = 0; y < master.height(); ++y) {
    for (int x = 0; x < master.width(); ++x) {
      master.set(x, y, max_cost(master.at(x, y), layer.at(x, y)));
    }
  }
}

}  // namespace delivery_bot_costmap
