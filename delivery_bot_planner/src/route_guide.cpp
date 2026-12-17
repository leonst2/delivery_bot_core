#include "delivery_bot_planner/route_guide.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "delivery_bot_geometry/angle.hpp"

namespace delivery_bot_planner
{

namespace dbg = delivery_bot_geometry;
namespace dbc = delivery_bot_collision;

namespace
{

constexpr std::uint32_t kUnreached = std::numeric_limits<std::uint32_t>::max();
constexpr double kStraight = 100.0;  // integer cost units per cell step
constexpr double kDiagonal = 141.0;

struct Neighbour
{
  int dx;
  int dy;
  double base;
};

constexpr std::array<Neighbour, 8> kNeighbours{{
  {1, 0, kStraight},
  {-1, 0, kStraight},
  {0, 1, kStraight},
  {0, -1, kStraight},
  {1, 1, kDiagonal},
  {1, -1, kDiagonal},
  {-1, 1, kDiagonal},
  {-1, -1, kDiagonal},
}};

// The cost of a step between two cells of costs a and b (0..100): its length times 1 + weight × mean cost / 100.
std::uint32_t step_cost(double base, int a, int b, double weight)
{
  return static_cast<std::uint32_t>(std::lround(base * (1.0 + weight * (a + b) / 200.0)));
}

constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();

// The cost field of route_2d: Dial's algorithm from the goal on integer step costs, in a fixed neighbour order.
class RouteField
{
public:
  RouteField(const dbc::Grid & grid, const dbc::DistanceField & field, double clearance, double weight)
  : width_(grid.width()),
    height_(grid.height()),
    weight_(std::max(weight, 0.0))
  {
    const std::size_t cells = static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
    // As DistanceHeuristic: a cell is open if the centroid can be somewhere in it.
    const double min_free = clearance - grid.resolution() * std::sqrt(2.0) / 2.0;
    open_.assign(cells, 0);
    cost_.assign(cells, 0);
    for (std::size_t i = 0; i < cells; ++i) {
      open_[i] = field.data()[i] >= min_free ? 1 : 0;
      cost_[i] = static_cast<std::uint8_t>(std::clamp(static_cast<int>(grid.data()[i]), 0, 100));
    }
    dist_.assign(cells, kUnreached);
  }

  /// Runs from `goal` until `start` is settled (a collision-free start is in an open cell anyway; it is opened so
  /// rounding never loses it). False if the start can't be reached.
  bool run(std::size_t goal, std::size_t start)
  {
    open_[start] = 1;
    const std::size_t count = step(kDiagonal, 100, 100) + 1;
    std::vector<std::vector<std::size_t>> buckets(count);
    dist_[goal] = 0;
    buckets[0].push_back(goal);
    std::size_t pending = 1;
    for (std::uint32_t d = 0; pending > 0; ++d) {
      std::vector<std::size_t> & bucket = buckets[d % count];
      while (!bucket.empty()) {
        const std::size_t index = bucket.back();
        bucket.pop_back();
        --pending;
        if (dist_[index] != d) {
          continue;  // reached more cheaply after it was queued here
        }
        if (index == start) {
          return true;
        }
        for (const Neighbour & nb : kNeighbours) {
          const std::size_t n = neighbour(index, nb);
          if (n == kNone || open_[n] == 0) {
            continue;
          }
          const std::uint32_t nd = d + step(nb.base, cost_[index], cost_[n]);
          if (nd < dist_[n]) {
            dist_[n] = nd;
            buckets[nd % count].push_back(n);
            ++pending;
          }
        }
      }
    }
    return false;
  }

  /// The cheapest neighbour of `index` on its way to the goal (the first one in kNeighbours on a tie); kNone if none.
  [[nodiscard]] std::size_t downhill(std::size_t index) const
  {
    std::size_t next = kNone;
    std::uint64_t best = std::numeric_limits<std::uint64_t>::max();
    for (const Neighbour & nb : kNeighbours) {
      const std::size_t n = neighbour(index, nb);
      if (n == kNone || dist_[n] >= dist_[index]) {  // unreached cells have the largest distance
        continue;
      }
      const std::uint64_t via = std::uint64_t{dist_[n]} + step(nb.base, cost_[index], cost_[n]);
      if (via < best) {
        best = via;
        next = n;
      }
    }
    return next;
  }

private:
  [[nodiscard]] std::size_t neighbour(std::size_t index, const Neighbour & nb) const
  {
    const auto w = static_cast<std::size_t>(width_);
    const int x = static_cast<int>(index % w) + nb.dx;
    const int y = static_cast<int>(index / w) + nb.dy;
    if (x < 0 || y < 0 || x >= width_ || y >= height_) {
      return kNone;
    }
    return static_cast<std::size_t>(y) * w + static_cast<std::size_t>(x);
  }

  [[nodiscard]] std::uint32_t step(double base, int a, int b) const { return step_cost(base, a, b, weight_); }

  int width_;
  int height_;
  double weight_;
  std::vector<std::uint8_t> open_;
  std::vector<std::uint8_t> cost_;
  std::vector<std::uint32_t> dist_;
};

}  // namespace

double Route2D::length() const
{
  double length = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    length += (points[i] - points[i - 1]).norm();
  }
  return length;
}

Route2D route_2d(
  const dbc::CollisionChecker & checker, const Eigen::Vector2d & start, const Eigen::Vector2d & goal, double clearance,
  double cost_weight)
{
  const dbc::Grid & grid = checker.grid();
  const dbc::CellIndex s = grid.world_to_cell(start.x(), start.y());
  const dbc::CellIndex g = grid.world_to_cell(goal.x(), goal.y());
  Route2D route;
  if (!grid.contains(s.x, s.y) || !grid.contains(g.x, g.y)) {
    return route;
  }
  const std::size_t start_index = grid.index(s.x, s.y);
  const std::size_t goal_index = grid.index(g.x, g.y);
  RouteField field(grid, checker.distance_field(), clearance, cost_weight);
  if (!field.run(goal_index, start_index)) {
    return route;
  }
  // Descend from the start: every step goes to the first neighbour on a cheapest way to the goal.
  const auto w = static_cast<std::size_t>(grid.width());
  route.points.push_back(start);
  for (std::size_t index = start_index; index != goal_index;) {
    index = field.downhill(index);
    if (index == kNone) {
      return {};  // can't happen: a settled cell always has a cheaper neighbour on its way to the goal
    }
    if (index != goal_index) {
      route.points.push_back(grid.cell_center(static_cast<int>(index % w), static_cast<int>(index / w)));
    }
  }
  route.points.push_back(goal);
  return route;
}

std::vector<dbg::Pose2> route_poses(const Route2D & route, const Eigen::Vector2d & centre, double heading_window)
{
  const std::vector<Eigen::Vector2d> & p = route.points;
  std::vector<double> s(p.size(), 0.0);
  for (std::size_t i = 1; i < p.size(); ++i) {
    s[i] = s[i - 1] + (p[i] - p[i - 1]).norm();
  }
  const double half = heading_window / 2.0;
  std::vector<dbg::Pose2> poses;
  poses.reserve(p.size());
  std::size_t back = 0;
  std::size_t ahead = 0;
  for (std::size_t i = 0; i < p.size(); ++i) {
    while (s[i] - s[back] > half) {
      ++back;
    }
    ahead = std::max(ahead, i);
    while (ahead + 1 < p.size() && s[ahead] - s[i] < half) {
      ++ahead;
    }
    const Eigen::Vector2d d = p[ahead] - p[back];
    const double yaw = d.squaredNorm() > 0.0 ? std::atan2(d.y(), d.x()) : 0.0;
    const dbg::Pose2 at_centre{p[i].x(), p[i].y(), yaw};
    const Eigen::Vector2d base = at_centre.transform(-centre);
    poses.emplace_back(base.x(), base.y(), yaw);
  }
  return poses;
}

GuidedPlan plan_guided(
  HybridAStar & fine, const dbc::CollisionChecker & route_map, const dbg::Pose2 & start, const dbg::Pose2 & goal,
  const RouteGuideParams & params, const PlanLimits & limits)
{
  GuidedPlan out;
  out.kinematic.error = PlanError::kNoPath;
  const Eigen::Vector2d & centre = fine.footprint_centre();
  const Route2D route = route_2d(
    route_map, start.transform(centre), goal.transform(centre), route_map.footprint().inscribed_radius(),
    fine.params().cost_weight);
  if (route.points.size() < 2) {
    return out;
  }
  std::vector<dbg::Pose2> poses = route_poses(route, centre, params.heading_window);
  poses.back() = {goal.x, goal.y, dbg::normalize_angle(goal.yaw)};
  std::vector<double> s(route.points.size(), 0.0);
  for (std::size_t i = 1; i < s.size(); ++i) {
    s[i] = s[i - 1] + (route.points[i] - route.points[i - 1]).norm();
  }

  const dbc::Grid & window = fine.checker().grid();
  const double x0 = window.origin_x();
  const double y0 = window.origin_y();
  const double x1 = x0 + window.width() * window.resolution();
  const double y1 = y0 + window.height() * window.resolution();
  const double margin = std::min(params.window_margin, 0.25 * std::min(x1 - x0, y1 - y0));
  const auto inside = [&](const Eigen::Vector2d & p, double m) {
    return p.x() >= x0 + m && p.y() >= y0 + m && p.x() <= x1 - m && p.y() <= y1 - m;
  };
  // The fine search can't leave the window: only the route up to where it first leaves the window counts.
  std::size_t leaves = 0;
  while (leaves < route.points.size() && inside(route.points[leaves], 0.0)) {
    ++leaves;
  }
  if (leaves == route.points.size()) {
    out.route_in_window = true;
    return out;
  }
  // The farthest route point before that with the margin to the window edge.
  std::ptrdiff_t i = -1;
  for (std::size_t k = 0; k < leaves; ++k) {
    if (inside(route.points[k], margin)) {
      i = static_cast<std::ptrdiff_t>(k);
    }
  }
  const auto at = [](const std::vector<double> & v, std::ptrdiff_t k) { return v[static_cast<std::size_t>(k)]; };
  for (int attempt = 0; attempt < params.attempts && i >= 0; ++attempt) {
    while (i >= 0 && at(s, i) >= params.min_subgoal_distance &&
           fine.checker().in_collision(poses[static_cast<std::size_t>(i)])) {
      --i;
    }
    if (i < 0 || at(s, i) < params.min_subgoal_distance) {
      break;
    }
    const dbg::Pose2 subgoal = poses[static_cast<std::size_t>(i)];
    const std::size_t expanded = out.kinematic.expanded;
    PlanResult result = fine.plan(start, subgoal, limits);
    ++out.attempts;
    result.expanded += expanded;
    if (result.error == PlanError::kNone) {
      out.kinematic = std::move(result);
      out.subgoal = subgoal;
      out.route.assign(poses.begin() + i + 1, poses.end());
      return out;
    }
    out.kinematic = std::move(result);
    if (out.kinematic.error != PlanError::kNoPath && out.kinematic.error != PlanError::kInvalidGoal) {
      return out;  // timeout, cancelled, invalid start: no point in another subgoal
    }
    const double back_to = at(s, i) - params.retry_step;
    while (i >= 0 && at(s, i) > back_to) {
      --i;
    }
  }
  out.kinematic.error = PlanError::kNoPath;
  out.kinematic.path = {};
  return out;
}

}  // namespace delivery_bot_planner
