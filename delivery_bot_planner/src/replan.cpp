#include "delivery_bot_planner/replan.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "delivery_bot_geometry/angle.hpp"
#include "delivery_bot_geometry/arc.hpp"
#include "delivery_bot_geometry/reeds_shepp.hpp"

namespace delivery_bot_planner
{

namespace dbg = delivery_bot_geometry;

dbg::Path suffix(const dbg::Path & path, double s)
{
  if (path.empty() || s >= path.length()) {
    return {path.end(), {}};
  }
  const double clamped = std::max(s, 0.0);
  const std::size_t i = path.segment_index_at(clamped);
  const dbg::Segment & first = path.segments()[i];
  const double remaining = path.segment_start_s(i + 1) - clamped;
  std::vector<dbg::Segment> segments{{first.curvature, first.direction() * remaining}};
  segments.insert(segments.end(), path.segments().begin() + static_cast<std::ptrdiff_t>(i) + 1, path.segments().end());
  return {path.pose_at(clamped), std::move(segments)};
}

dbg::Path prefix(const dbg::Path & path, double s)
{
  if (path.empty() || s >= path.length()) {
    return path;
  }
  const double clamped = std::max(s, 0.0);
  std::vector<dbg::Segment> segments;
  for (std::size_t i = 0; i < path.segments().size(); ++i) {
    const dbg::Segment & segment = path.segments()[i];
    const double start = path.segment_start_s(i);
    if (start >= clamped) {
      break;
    }
    const double length = std::min(std::abs(segment.length), clamped - start);
    segments.push_back({segment.curvature, segment.direction() * length});
  }
  return {path.start(), std::move(segments)};
}

std::optional<double> first_collision(
  const delivery_bot_collision::CollisionChecker & checker, const dbg::Path & path, double window)
{
  const dbg::Path checked = prefix(path, window);
  if (checked.empty()) {
    return checker.in_collision(checked.start()) ? std::optional<double>(0.0) : std::nullopt;
  }
  // As path_in_collision(path, {true, true}): the start and the path's real end (the goal) are refined, a window cut
  // isn't.
  const bool whole = checked.length() >= path.length() - 1e-9;
  for (std::size_t i = 0; i < checked.segments().size(); ++i) {
    const bool first = i == 0;
    const bool last = whole && i + 1 == checked.segments().size();
    if (checker.segment_in_collision(checked.segment_start_pose(i), checked.segments()[i], {first, last})) {
      return checked.segment_start_s(i);
    }
  }
  return std::nullopt;
}

namespace
{

constexpr double kMinJoin = 0.2;  // m: closer to a cusp or the goal than this, no join is tried

std::string format(const char * pattern, double a, double b = 0.0)
{
  std::array<char, 96> text{};
  std::snprintf(text.data(), text.size(), pattern, a, b);
  return text.data();
}

}  // namespace

ReuseResult reuse_previous(
  const HybridAStar & planner, const dbg::Path & previous, const dbg::Pose2 & previous_goal, const dbg::Pose2 & start,
  const dbg::Pose2 & goal, const ReuseParams & params)
{
  if (previous.empty()) {
    return {std::nullopt, "first plan"};
  }
  if (!dbg::approx_equal(previous_goal, goal, 1e-6)) {
    return {std::nullopt, "goal changed"};
  }
  const dbg::TrackingError error = dbg::tracking_error(previous, start);
  if (
    std::abs(error.cross_track) > params.max_offset || dbg::distance(error.reference, start) > params.max_offset ||
    std::abs(error.heading) > params.max_heading_error) {
    return {
      std::nullopt, format(
                      "off the path (%.2f m, %.0f deg)", dbg::distance(error.reference, start),
                      std::abs(error.heading) * 180.0 / dbg::kPi)};
  }
  const double radius = planner.params().motion.min_turning_radius;
  const int direction = previous.direction_at(error.s);
  // Rejoin within the same driving direction: at most up to the next cusp of the old path, or its end.
  double limit = previous.length();
  for (std::size_t i = previous.segment_index_at(error.s); i < previous.segments().size(); ++i) {
    if (previous.segment_start_s(i) > error.s && previous.segments()[i].direction() != direction) {
      limit = previous.segment_start_s(i);
      break;
    }
  }
  if (limit - error.s < kMinJoin) {
    return {std::nullopt, limit < previous.length() ? "at a cusp" : "at the goal"};
  }
  std::optional<double> blocked;
  double last_join = -1.0;
  for (const double ahead : params.join_ahead) {
    // Close to a cusp or the goal the join points move up to it (one attempt there).
    const double s_join = std::min(error.s + ahead, limit);
    if (s_join <= last_join) {
      break;
    }
    last_join = s_join;
    const double distance = s_join - error.s;
    const dbg::CurveCandidate join = dbg::reeds_shepp_shortest(start, previous.pose_at(s_join), radius);
    if (
      join.path.cusp_count() > 0 || join.path.length() > params.max_stretch * distance ||
      (!join.path.empty() && join.path.direction_at(0.0) != direction)) {
      continue;
    }
    const dbg::Path rest = suffix(previous, s_join);
    std::vector<dbg::Segment> segments = join.path.segments();
    segments.insert(segments.end(), rest.segments().begin(), rest.segments().end());
    dbg::Path joined(start, std::move(segments));
    // The map may have changed since the previous plan: check the stretch ahead.
    const auto hit = first_collision(planner.checker(), joined, params.check_window);
    if (!hit) {
      return {std::move(joined), {}};
    }
    blocked = blocked ? std::min(*blocked, *hit) : *hit;
  }
  if (blocked) {
    return {std::nullopt, format("blocked %.1f m ahead", *blocked)};
  }
  return {std::nullopt, "no join"};
}

}  // namespace delivery_bot_planner
