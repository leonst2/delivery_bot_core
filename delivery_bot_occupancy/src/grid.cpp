#include "delivery_bot_occupancy/grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace delivery_bot_occupancy
{

Grid::Grid(GridParameters params, bool rolling, int origin_x, int origin_y)
: params_(params),
  rolling_(rolling),
  origin_x_(origin_x),
  origin_y_(origin_y)
{
  if (
    params.width <= 0 || params.height <= 0 || !std::isfinite(params.resolution) || params.resolution <= 0 ||
    !std::isfinite(params.max_range) || params.max_range <= 0 || !std::isfinite(params.hit) || params.hit <= 0 ||
    !std::isfinite(params.miss) || params.miss >= 0 || !std::isfinite(params.min_odds) ||
    !std::isfinite(params.max_odds) || params.min_odds >= 0 || params.max_odds <= 0 ||
    static_cast<std::int64_t>(params.width) * params.height > 50'000'000 ||
    static_cast<std::int64_t>(origin_x) + params.width > std::numeric_limits<int>::max() ||
    static_cast<std::int64_t>(origin_y) + params.height > std::numeric_limits<int>::max()) {
    throw std::invalid_argument("invalid occupancy grid parameters");
  }
  grid_.resize(static_cast<std::size_t>(params.width) * static_cast<std::size_t>(params.height));
}

std::size_t Grid::index(int x, int y) const
{
  const int ix = (x % params_.width + params_.width) % params_.width;
  const int iy = (y % params_.height + params_.height) % params_.height;
  return static_cast<std::size_t>(iy) * params_.width + ix;
}

bool Grid::inside(int x, int y) const
{
  return x >= origin_x_ && x < origin_x_ + params_.width && y >= origin_y_ && y < origin_y_ + params_.height;
}

void Grid::clear_region(int left, int bottom, int right, int top)
{
  for (int y = bottom; y < top; ++y) {
    for (int x = left; x < right; ++x) {
      grid_[index(x, y)] = Cell{};
    }
  }
}

void Grid::center(double x, double y)
{
  if (!rolling_) {
    return;
  }
  const int half_width = params_.width / 2;
  const int half_height = params_.height / 2;
  const double cell_x = std::floor(x / params_.resolution) - half_width;
  const double cell_y = std::floor(y / params_.resolution) - half_height;
  if (
    !std::isfinite(cell_x) || !std::isfinite(cell_y) || cell_x < std::numeric_limits<int>::min() ||
    cell_y < std::numeric_limits<int>::min() || cell_x > std::numeric_limits<int>::max() - params_.width ||
    cell_y > std::numeric_limits<int>::max() - params_.height) {
    throw std::invalid_argument("robot position outside supported grid coordinates");
  }
  const int next_x = static_cast<int>(cell_x);
  const int next_y = static_cast<int>(cell_y);
  const int old_x = origin_x_;
  const int old_y = origin_y_;
  if (next_x == old_x && next_y == old_y) {
    return;
  }
  if (
    std::abs(static_cast<long long>(next_x) - old_x) >= params_.width ||
    std::abs(static_cast<long long>(next_y) - old_y) >= params_.height) {
    std::fill(grid_.begin(), grid_.end(), Cell{});
  } else {
    const int right = next_x + params_.width;
    const int top = next_y + params_.height;
    const int overlap_left = std::max(next_x, old_x);
    const int overlap_right = std::min(right, old_x + params_.width);
    clear_region(next_x, next_y, std::min(old_x, right), top);
    clear_region(std::max(next_x, old_x + params_.width), next_y, right, top);
    clear_region(overlap_left, next_y, overlap_right, std::min(old_y, top));
    clear_region(overlap_left, std::max(next_y, old_y + params_.height), overlap_right, top);
  }
  origin_x_ = next_x;
  origin_y_ = next_y;
}

void Grid::mark(int x, int y, bool hit)
{
  if (!inside(x, y)) {
    return;
  }
  const auto i = index(x, y);
  auto & cell = grid_[i];
  if (cell.stamp != stamp_) {
    cell.stamp = stamp_;
    cell.pending = 0;
    touched_.push_back(i);
  }
  cell.pending = std::max(cell.pending, static_cast<std::uint8_t>(hit ? 2 : 1));
}

void Grid::ray(Point start, Point end, bool hit)
{
  const double dx = end.x - start.x;
  const double dy = end.y - start.y;
  const double distance = std::hypot(dx, dy);
  if (!std::isfinite(distance)) {
    return;
  }
  if (distance > params_.max_range) {
    end = {start.x + dx * params_.max_range / distance, start.y + dy * params_.max_range / distance};
    hit = false;
  }
  // Clip before converting to grid coordinates, including rays whose endpoints lie outside the window.
  const double min_x = origin_x_ * params_.resolution;
  const double min_y = origin_y_ * params_.resolution;
  const double max_x = std::nextafter((origin_x_ + params_.width) * params_.resolution, min_x);
  const double max_y = std::nextafter((origin_y_ + params_.height) * params_.resolution, min_y);
  const double rx = end.x - start.x;
  const double ry = end.y - start.y;
  double first = 0.0;
  double last = 1.0;
  const auto clip = [&first, &last](double p, double q) {
    if (p == 0) {
      return q >= 0;
    }
    const double r = q / p;
    if (p < 0) {
      first = std::max(first, r);
    } else {
      last = std::min(last, r);
    }
    return first <= last;
  };
  if (
    !clip(-rx, start.x - min_x) || !clip(rx, max_x - start.x) || !clip(-ry, start.y - min_y) ||
    !clip(ry, max_y - start.y)) {
    return;
  }
  const Point clipped_start = first == 0.0 ? start : Point{start.x + first * rx, start.y + first * ry};
  const Point clipped_end = last == 1.0 ? end : Point{start.x + last * rx, start.y + last * ry};
  const auto cell_at = [this](double coordinate, int origin, int extent) {
    return static_cast<int>(std::clamp(
      std::floor(coordinate / params_.resolution), static_cast<double>(origin),
      static_cast<double>(origin + extent - 1)));
  };
  int x = cell_at(clipped_start.x, origin_x_, params_.width);
  int y = cell_at(clipped_start.y, origin_y_, params_.height);
  const int x_end = cell_at(clipped_end.x, origin_x_, params_.width);
  const int y_end = cell_at(clipped_end.y, origin_y_, params_.height);
  hit = hit && end.x >= min_x && end.x <= max_x && end.y >= min_y && end.y <= max_y;
  const int step_x = x < x_end ? 1 : -1;
  const int step_y = y < y_end ? 1 : -1;
  const int delta_x = std::abs(x_end - x);
  const int delta_y = -std::abs(y_end - y);
  int error = delta_x + delta_y;
  while (true) {
    const bool endpoint = x == x_end && y == y_end;
    mark(x, y, endpoint && hit && last == 1.0);
    if (endpoint) {
      break;
    }
    const int doubled = 2 * error;
    if (doubled >= delta_y) {
      error += delta_y;
      x += step_x;
    }
    if (doubled <= delta_x) {
      error += delta_x;
      y += step_y;
    }
  }
}

void Grid::update(Point origin, const std::vector<Point> & hits, bool free_only)
{
  if (!std::isfinite(origin.x) || !std::isfinite(origin.y)) {
    throw std::invalid_argument("non-finite sensor origin");
  }
  if (++stamp_ == 0) {
    for (auto & cell : grid_) {
      cell.stamp = 0;
    }
    stamp_ = 1;
  }
  touched_.clear();
  for (const auto & point : hits) {
    ray(origin, point, !free_only);
  }
  for (const auto i : touched_) {
    auto & cell = grid_[i];
    cell.odds =
      std::clamp(cell.odds + (cell.pending == 2 ? params_.hit : params_.miss), params_.min_odds, params_.max_odds);
    cell.observed = true;
  }
}

std::vector<std::int8_t> Grid::cells() const
{
  std::vector<std::int8_t> out(grid_.size());
  for (int y = 0; y < params_.height; ++y) {
    for (int x = 0; x < params_.width; ++x) {
      const auto & cell = grid_[index(origin_x_ + x, origin_y_ + y)];
      const auto i = static_cast<std::size_t>(y) * params_.width + x;
      out[i] = static_cast<std::int8_t>(cell.observed ? std::lround(100.0 / (1.0 + std::exp(-cell.odds))) : -1);
    }
  }
  return out;
}

}  // namespace delivery_bot_occupancy
