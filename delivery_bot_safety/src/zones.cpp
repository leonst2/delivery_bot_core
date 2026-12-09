#include "delivery_bot_safety/zones.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "delivery_bot_geometry/path.hpp"
#include "delivery_bot_geometry/se2.hpp"

namespace delivery_bot_safety
{

namespace dbg = delivery_bot_geometry;

namespace
{

bool positive(double value) { return value > 0.0 && std::isfinite(value); }

// Is `p` inside (or on) the counter-clockwise convex polygon?
bool inside(const std::vector<Eigen::Vector2d> & polygon, const Eigen::Vector2d & p)
{
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const Eigen::Vector2d & a = polygon[i];
    const Eigen::Vector2d & b = polygon[(i + 1) % polygon.size()];
    const Eigen::Vector2d edge = b - a;
    const Eigen::Vector2d to_p = p - a;
    if (edge.x() * to_p.y() - edge.y() * to_p.x() < 0.0) {
      return false;
    }
  }
  return true;
}

}  // namespace

void ZoneParams::validate() const
{
  const bool ok = reaction_time >= 0.0 && std::isfinite(reaction_time) && positive(decel) && margin >= 0.0 &&
                  std::isfinite(margin) && slow_length >= 0.0 && std::isfinite(slow_length) && positive(sample_step) &&
                  positive(wheelbase);
  if (!ok) {
    throw std::invalid_argument(
      "ZoneParams: need finite reaction_time, margin, slow_length >= 0 and decel, "
      "sample_step, wheelbase > 0");
  }
}

SafetyZones::SafetyZones(const delivery_bot_collision::Footprint & footprint, ZoneParams params)
: params_(params)
{
  params_.validate();
  vertices_ = footprint.padded(params_.sample_step / 2.0).vertices();
  for (const auto & v : vertices_) {
    reach_ = std::max(reach_, v.norm());
  }
}

double SafetyZones::stop_distance(double speed) const
{
  const double v = std::abs(speed);
  return v * params_.reaction_time + v * v / (2.0 * params_.decel) + params_.margin;
}

double SafetyZones::curvature(double steering_angle) const { return std::tan(steering_angle) / params_.wheelbase; }

double SafetyZones::first_hit(
  const std::vector<Eigen::Vector2d> & points, const Motion & motion, double max_length) const
{
  // Only points the sweep can reach: within max_length + the footprint's reach of base_link.
  const double radius = max_length + reach_;
  std::vector<Eigen::Vector2d> near;
  near.reserve(points.size());
  for (const auto & p : points) {
    if (p.allFinite() && p.squaredNorm() <= radius * radius) {
      near.push_back(p);
    }
  }
  if (near.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  const double direction = motion.speed < 0.0 ? -1.0 : 1.0;
  const auto samples = static_cast<int>(std::ceil(max_length / params_.sample_step));
  for (int i = 0; i <= samples; ++i) {
    const double s = std::min(i * params_.sample_step, max_length);
    const dbg::Pose2 pose = dbg::advance(dbg::Pose2{}, motion.curvature, direction * s);
    const dbg::Pose2 to_local = pose.inverse();
    for (const auto & p : near) {
      if (inside(vertices_, to_local.transform(p))) {
        return s;
      }
    }
  }
  return std::numeric_limits<double>::infinity();
}

ZoneResult SafetyZones::evaluate(const std::vector<Eigen::Vector2d> & points, const Motion & motion) const
{
  ZoneResult result;
  result.stop_distance = stop_distance(motion.speed);
  result.hit = std::numeric_limits<double>::infinity();
  if (motion.speed == 0.0 || !std::isfinite(motion.speed) || !std::isfinite(motion.curvature)) {
    return result;
  }
  result.hit = first_hit(points, motion, result.stop_distance + params_.slow_length);
  if (result.hit <= result.stop_distance) {
    result.zone = Zone::kStop;
    result.scale = 0.0;
  } else if (std::isfinite(result.hit)) {
    result.zone = Zone::kSlow;
    result.scale =
      params_.slow_length > 0.0 ? std::clamp((result.hit - result.stop_distance) / params_.slow_length, 0.0, 1.0) : 1.0;
  }
  return result;
}

}  // namespace delivery_bot_safety
