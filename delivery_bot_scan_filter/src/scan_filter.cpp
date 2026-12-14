#include "delivery_bot_scan_filter/scan_filter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace delivery_bot_scan_filter
{

namespace
{

constexpr double kTwoPi = 6.283185307179586;

bool in_sector(double angle, const AngularMask & mask)
{
  double span = mask.end - mask.start;
  if (span >= kTwoPi) {
    return true;
  }
  if (span < 0.0) {
    span += kTwoPi;
  }
  double offset = std::fmod(angle - mask.start, kTwoPi);
  if (offset < 0.0) {
    offset += kTwoPi;
  }
  return offset <= span;
}

// Index of the beam `offset` away from `i`, or -1 when it is off the scan (wraps around for a full circle).
int neighbour(int i, int offset, int count, bool circular)
{
  const int j = i + offset;
  if (circular) {
    return ((j % count) + count) % count;
  }
  return (j < 0 || j >= count) ? -1 : j;
}

bool is_circular(const ScanGeometry & geometry, int count)
{
  return count >= 3 && count * geometry.angle_increment >= kTwoPi - 0.5 * geometry.angle_increment;
}

}  // namespace

ScanFilter::ScanFilter(ScanFilterParams params) { set_params(std::move(params)); }

void ScanFilter::set_params(ScanFilterParams params)
{
  if (params.median_window < 3 || params.median_window % 2 == 0) {
    throw std::invalid_argument("median_window must be odd and >= 3");
  }
  if (params.isolation_window < 1 || params.isolation_min_neighbors < 0) {
    throw std::invalid_argument("isolation_window must be >= 1 and isolation_min_neighbors >= 0");
  }
  if (
    params.median_abs < 0.0 || params.median_rel < 0.0 || params.isolation_distance < 0.0 ||
    params.isolation_scale < 0.0 || params.footprint_padding < 0.0 || !std::isfinite(params.ground_min_height)) {
    throw std::invalid_argument("tolerances and padding must not be negative");
  }
  params_ = std::move(params);
}

void ScanFilter::apply(
  const ScanGeometry & geometry, const SensorPose & pose, const std::vector<float> & ranges,
  std::vector<std::uint8_t> & keep)
{
  const std::size_t count = ranges.size();
  alive_.assign(count, 1);

  const double cos_yaw = std::cos(pose.yaw);
  const double sin_yaw = std::sin(pose.yaw);
  const Rectangle & box = params_.footprint;
  const double pad = params_.footprint_padding;
  // Height of a base_link point above the ground under base_link: the z row of Ry(pitch) * Rx(roll).
  const double height_x = -std::sin(pose.base_pitch);
  const double height_y = std::cos(pose.base_pitch) * std::sin(pose.base_roll);
  const double height_z = std::cos(pose.base_pitch) * std::cos(pose.base_roll);
  const bool check_ground = params_.ground_enabled;

  for (std::size_t i = 0; i < count; ++i) {
    const auto range = static_cast<double>(ranges[i]);
    if (!std::isfinite(range) || range <= 0.0 || range < geometry.range_min || range >= geometry.range_max) {
      alive_[i] = 0;
      continue;
    }
    if (params_.range_enabled && (range < params_.min_range || range > params_.max_range)) {
      alive_[i] = 0;
      continue;
    }
    const double angle = geometry.angle_min + static_cast<double>(i) * geometry.angle_increment;
    if (
      params_.masks_enabled && std::any_of(
                                 params_.masks.begin(), params_.masks.end(),
                                 [angle](const AngularMask & mask) { return in_sector(angle, mask); })) {
      alive_[i] = 0;
      continue;
    }
    if (!params_.footprint_enabled && !check_ground) {
      continue;
    }
    const double lx = range * std::cos(angle);
    const double ly = range * std::sin(angle);
    const double x = pose.x + cos_yaw * lx - sin_yaw * ly;
    const double y = pose.y + sin_yaw * lx + cos_yaw * ly;
    if (
      params_.footprint_enabled && x >= box.x_min - pad && x <= box.x_max + pad && y >= box.y_min - pad &&
      y <= box.y_max + pad) {
      alive_[i] = 0;
      continue;
    }
    if (check_ground && height_x * x + height_y * y + height_z * pose.z < params_.ground_min_height) {
      alive_[i] = 0;
    }
  }

  if (params_.median_enabled) {
    median_stage(geometry, ranges);
  }
  if (params_.isolation_enabled) {
    isolation_stage(geometry, ranges);
  }
  keep = alive_;
}

// The stages below decide on the beams that were alive when they started, so the result doesn't depend on the
// scan direction.
void ScanFilter::median_stage(const ScanGeometry & geometry, const std::vector<float> & ranges)
{
  const int count = static_cast<int>(ranges.size());
  const bool circular = is_circular(geometry, count);
  const int half = params_.median_window / 2;
  next_ = alive_;
  window_.resize(static_cast<std::size_t>(params_.median_window));

  for (int i = 0; i < count; ++i) {
    if (alive_[static_cast<std::size_t>(i)] == 0) {
      continue;
    }
    int used = 0;
    const int first_offset = circular ? -std::min(half, count / 2) : -half;
    const int last_offset = circular ? std::min(half, (count - 1) / 2) : half;
    for (int offset = first_offset; offset <= last_offset; ++offset) {
      const int j = neighbour(i, offset, count, circular);
      if (j >= 0 && alive_[static_cast<std::size_t>(j)] != 0) {
        // Insertion sort: the window is a handful of beams.
        const float value = ranges[static_cast<std::size_t>(j)];
        int k = used++;
        while (k > 0 && window_[static_cast<std::size_t>(k - 1)] > value) {
          window_[static_cast<std::size_t>(k)] = window_[static_cast<std::size_t>(k - 1)];
          --k;
        }
        window_[static_cast<std::size_t>(k)] = value;
      }
    }
    if (used < 3) {
      continue;  // not enough company to call it a spike; the isolation stage decides
    }
    const auto median = static_cast<double>(window_[static_cast<std::size_t>(used / 2)]);
    const double deviation = std::fabs(static_cast<double>(ranges[static_cast<std::size_t>(i)]) - median);
    if (deviation > params_.median_abs + params_.median_rel * median) {
      next_[static_cast<std::size_t>(i)] = 0;
    }
  }
  alive_.swap(next_);
}

void ScanFilter::isolation_stage(const ScanGeometry & geometry, const std::vector<float> & ranges)
{
  const int count = static_cast<int>(ranges.size());
  const bool circular = is_circular(geometry, count);
  next_ = alive_;

  for (int i = 0; i < count; ++i) {
    if (alive_[static_cast<std::size_t>(i)] == 0) {
      continue;
    }
    const auto ri = static_cast<double>(ranges[static_cast<std::size_t>(i)]);
    int supporters = 0;
    const int first_offset = circular ? -std::min(params_.isolation_window, count / 2) : -params_.isolation_window;
    const int last_offset = circular ? std::min(params_.isolation_window, (count - 1) / 2) : params_.isolation_window;
    for (int offset = first_offset; offset <= last_offset && supporters < params_.isolation_min_neighbors; ++offset) {
      const int j = offset == 0 ? -1 : neighbour(i, offset, count, circular);
      if (j < 0 || alive_[static_cast<std::size_t>(j)] == 0) {
        continue;
      }
      const auto rj = static_cast<double>(ranges[static_cast<std::size_t>(j)]);
      const double angle = std::abs(offset) * geometry.angle_increment;
      const double gap_squared = ri * ri + rj * rj - 2.0 * ri * rj * std::cos(angle);
      const double tolerance = params_.isolation_distance + params_.isolation_scale * std::min(ri, rj) * angle;
      if (gap_squared <= tolerance * tolerance) {
        ++supporters;
      }
    }
    if (supporters < params_.isolation_min_neighbors) {
      next_[static_cast<std::size_t>(i)] = 0;
    }
  }
  alive_.swap(next_);
}

void ScanFilter::to_points(
  const ScanGeometry & geometry, const SensorPose & pose, const std::vector<float> & ranges,
  const std::vector<float> & intensities, const std::vector<std::uint8_t> & keep, std::vector<Point> & points)
{
  points.clear();
  const double cos_yaw = std::cos(pose.yaw);
  const double sin_yaw = std::sin(pose.yaw);
  const bool has_intensity = intensities.size() == ranges.size();
  for (std::size_t i = 0; i < ranges.size() && i < keep.size(); ++i) {
    if (keep[i] == 0) {
      continue;
    }
    const double angle = geometry.angle_min + static_cast<double>(i) * geometry.angle_increment;
    const double lx = static_cast<double>(ranges[i]) * std::cos(angle);
    const double ly = static_cast<double>(ranges[i]) * std::sin(angle);
    points.push_back(
      {static_cast<float>(pose.x + cos_yaw * lx - sin_yaw * ly),
       static_cast<float>(pose.y + sin_yaw * lx + cos_yaw * ly), static_cast<float>(pose.z),
       has_intensity ? intensities[i] : 0.0F});
  }
}

void ScanFilter::no_return_points(
  const ScanGeometry & geometry, const SensorPose & pose, const std::vector<float> & ranges,
  std::vector<Point> & points) const
{
  points.clear();
  if (
    !std::isfinite(geometry.range_max) || geometry.range_max <= 0.0 || !std::isfinite(geometry.range_min) ||
    geometry.range_min < 0.0 || geometry.range_min >= geometry.range_max) {
    return;
  }
  const double limit = params_.range_enabled ? std::min(geometry.range_max, params_.max_range) : geometry.range_max;
  if (
    !std::isfinite(limit) || limit <= 0.0 || limit < geometry.range_min ||
    (params_.range_enabled && limit < params_.min_range)) {
    return;
  }
  const double cos_yaw = std::cos(pose.yaw);
  const double sin_yaw = std::sin(pose.yaw);
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double range = ranges[i];
    if (range != std::numeric_limits<double>::infinity() && range != geometry.range_max) {
      continue;
    }
    const double angle = geometry.angle_min + static_cast<double>(i) * geometry.angle_increment;
    if (
      params_.masks_enabled && std::any_of(
                                 params_.masks.begin(), params_.masks.end(),
                                 [angle](const AngularMask & mask) { return in_sector(angle, mask); })) {
      continue;
    }
    const double lx = limit * std::cos(angle);
    const double ly = limit * std::sin(angle);
    const double x = pose.x + cos_yaw * lx - sin_yaw * ly;
    const double y = pose.y + sin_yaw * lx + cos_yaw * ly;
    const Rectangle & box = params_.footprint;
    const double pad = params_.footprint_padding;
    if (
      params_.footprint_enabled && x >= box.x_min - pad && x <= box.x_max + pad && y >= box.y_min - pad &&
      y <= box.y_max + pad) {
      continue;
    }
    points.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(pose.z), 0.0F});
  }
}

}  // namespace delivery_bot_scan_filter
