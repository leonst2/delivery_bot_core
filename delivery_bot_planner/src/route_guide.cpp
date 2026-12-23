#include "delivery_bot_planner/route_guide.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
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

// The cost field of route_2d: A* from the goal towards the start with Dial's buckets on integer step costs, in a fixed
// neighbour order. The heuristic is the octile distance to the start in the same units (100 straight, 141 diagonal),
// which no step undercuts (a step costs at least its base) and which changes by at most a step's base between
// neighbours: consistent, so a settled cell's distance is final, as in Dijkstra, but far fewer cells are settled.
class RouteField
{
public:
  RouteField(const RouteMap & map, double clearance, double weight, RouteWorkspace & workspace)
  : grid_(map.geometry()),
    map_(map),
    width_(grid_.width()),
    height_(grid_.height()),
    weight_(std::max(weight, 0.0)),
    // As DistanceHeuristic: a cell is open if the centroid can be somewhere in it.
    min_free_(clearance - grid_.resolution() * std::sqrt(2.0) / 2.0),
    dist_(workspace.distances),
    touched_(workspace.touched)
  {
    const std::size_t cells = static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
    if (dist_.size() != cells) {
      dist_.assign(cells, kUnreached);  // a new grid size: once per coarse map
    }
    touched_.clear();
  }

  RouteField(const RouteField &) = delete;
  RouteField & operator=(const RouteField &) = delete;
  RouteField(RouteField &&) = delete;
  RouteField & operator=(RouteField &&) = delete;

  /// Leaves every distance unreached again, for the next route.
  ~RouteField()
  {
    for (const std::size_t index : touched_) {
      dist_[index] = kUnreached;
    }
    touched_.clear();
  }

  /// Closes every cell whose centre lies in the disk.
  void block(const BlockedDisk & disk)
  {
    const double r = std::max(disk.radius, 0.0);
    const dbc::CellIndex lo = grid_.world_to_cell(disk.centre.x() - r, disk.centre.y() - r);
    const dbc::CellIndex hi = grid_.world_to_cell(disk.centre.x() + r, disk.centre.y() + r);
    for (int y = std::max(lo.y, 0); y <= std::min(hi.y, height_ - 1); ++y) {
      for (int x = std::max(lo.x, 0); x <= std::min(hi.x, width_ - 1); ++x) {
        if ((grid_.cell_center(x, y) - disk.centre).squaredNorm() <= r * r) {
          set(grid_.index(x, y), kBlocked);
        }
      }
    }
  }

  /// Runs from `goal` until `start` is settled (a collision-free start is in an open cell anyway; it is opened so
  /// rounding never loses it). False if the start can't be reached.
  bool run(std::size_t goal, std::size_t start)
  {
    start_ = start;
    if (dist_[start] == kBlocked) {
      dist_[start] = kUnreached;  // stays in touched_
    }
    // A step raises the key (distance + heuristic) by its cost plus at most its base: at most two diagonal steps.
    const std::size_t count = 2 * static_cast<std::size_t>(step(kDiagonal, 100, 100)) + 1;
    std::vector<std::vector<std::size_t>> buckets(count);
    set(goal, 0);
    const std::uint64_t first = heuristic(goal);
    buckets[first % count].push_back(goal);
    std::size_t pending = 1;
    for (std::uint64_t key = first; pending > 0; ++key) {
      std::vector<std::size_t> & bucket = buckets[key % count];
      while (!bucket.empty()) {
        const std::size_t index = bucket.back();
        bucket.pop_back();
        --pending;
        const std::uint32_t d = dist_[index];
        if (std::uint64_t{d} + heuristic(index) != key) {
          continue;  // reached more cheaply after it was queued here
        }
        if (index == start) {
          return true;
        }
        for (const Neighbour & nb : kNeighbours) {
          const std::size_t n = neighbour(index, nb);
          if (n == kNone || !open(n)) {
            continue;
          }
          const std::uint32_t nd = d + step(nb.base, cost(index), cost(n));
          if (nd < dist_[n]) {
            set(n, nd);
            buckets[(std::uint64_t{nd} + heuristic(n)) % count].push_back(n);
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
      if (n == kNone || dist_[n] >= dist_[index]) {  // unreached and blocked cells have the largest distances
        continue;
      }
      const std::uint64_t via = std::uint64_t{dist_[n]} + step(nb.base, cost(index), cost(n));
      if (via < best) {
        best = via;
        next = n;
      }
    }
    return next;
  }

private:
  static constexpr std::uint32_t kBlocked = kUnreached - 1;

  void set(std::size_t index, std::uint32_t value)
  {
    if (dist_[index] == kUnreached) {
      touched_.push_back(index);
    }
    dist_[index] = value;
  }

  [[nodiscard]] bool open(std::size_t index) const
  {
    const std::uint32_t d = dist_[index];
    return d != kBlocked && (index == start_ || d != kUnreached || map_.distance(index) >= min_free_);
  }

  [[nodiscard]] int cost(std::size_t index) const { return std::clamp(static_cast<int>(map_.cost(index)), 0, 100); }

  // The octile distance to the start's cell, in step cost units.
  [[nodiscard]] std::uint64_t heuristic(std::size_t index) const
  {
    const auto w = static_cast<std::size_t>(width_);
    const auto dx = static_cast<std::uint64_t>(std::abs(static_cast<long>(index % w) - static_cast<long>(start_ % w)));
    const auto dy = static_cast<std::uint64_t>(std::abs(static_cast<long>(index / w) - static_cast<long>(start_ / w)));
    return static_cast<std::uint64_t>(kStraight) * std::max(dx, dy) +
           static_cast<std::uint64_t>(kDiagonal - kStraight) * std::min(dx, dy);
  }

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

  const dbc::Grid & grid_;  // geometry only
  const RouteMap & map_;
  int width_;
  int height_;
  double weight_;
  double min_free_;
  std::size_t start_{0};
  std::vector<std::uint32_t> & dist_;   // kUnreached, kBlocked or the distance to the goal found so far
  std::vector<std::size_t> & touched_;  // every cell of dist_ that is no longer kUnreached
};

}  // namespace

const std::vector<BlockedDisk> & RouteBlocks::for_goal(const dbg::Pose2 & goal)
{
  if (!goal_ || !dbg::approx_equal(*goal_, goal, 1e-6)) {
    goal_ = goal;
    disks_.clear();
  }
  return disks_;
}

void RouteBlocks::add(const dbg::Pose2 & goal, const std::vector<BlockedDisk> & disks, std::size_t max_disks)
{
  for_goal(goal);
  disks_.insert(disks_.end(), disks.begin(), disks.end());
  if (disks_.size() > max_disks) {
    disks_.erase(disks_.begin(), disks_.end() - static_cast<std::ptrdiff_t>(max_disks));
  }
}

void RouteBlocks::clear()
{
  disks_.clear();
  ++generation_;
}

double Route2D::length() const
{
  double length = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    length += (points[i] - points[i - 1]).norm();
  }
  return length;
}

Route2D route_2d(
  const RouteMap & map, const Eigen::Vector2d & start, const Eigen::Vector2d & goal, double clearance,
  double cost_weight, const std::vector<BlockedDisk> & blocked, RouteWorkspace * workspace)
{
  const dbc::Grid & grid = map.geometry();
  const dbc::CellIndex s = grid.world_to_cell(start.x(), start.y());
  const dbc::CellIndex g = grid.world_to_cell(goal.x(), goal.y());
  Route2D route;
  if (!grid.contains(s.x, s.y) || !grid.contains(g.x, g.y)) {
    return route;
  }
  const std::size_t start_index = grid.index(s.x, s.y);
  const std::size_t goal_index = grid.index(g.x, g.y);
  RouteWorkspace local;
  RouteField field(map, clearance, cost_weight, workspace != nullptr ? *workspace : local);
  for (const BlockedDisk & disk : blocked) {
    field.block(disk);
  }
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

namespace
{

struct WindowCut
{
  bool route_in_window{false};  // the route never leaves the window
  std::ptrdiff_t subgoal{-1};   // the first subgoal candidate, -1: none
};

// The farthest route point, before the route first leaves the window, with the margin to the window edge (at most a
// quarter of the window's smaller side): the fine search can't leave the window.
WindowCut cut_at_window(const dbc::Grid & window, const Route2D & route, double window_margin)
{
  const double x0 = window.origin_x();
  const double y0 = window.origin_y();
  const double x1 = x0 + window.width() * window.resolution();
  const double y1 = y0 + window.height() * window.resolution();
  const double margin = std::min(window_margin, 0.25 * std::min(x1 - x0, y1 - y0));
  const auto inside = [&](const Eigen::Vector2d & p, double m) {
    return p.x() >= x0 + m && p.y() >= y0 + m && p.x() <= x1 - m && p.y() <= y1 - m;
  };
  WindowCut cut;
  std::size_t leaves = 0;
  while (leaves < route.points.size() && inside(route.points[leaves], 0.0)) {
    ++leaves;
  }
  cut.route_in_window = leaves == route.points.size();
  for (std::size_t k = 0; k < leaves && !cut.route_in_window; ++k) {
    if (inside(route.points[k], margin)) {
      cut.subgoal = static_cast<std::ptrdiff_t>(k);
    }
  }
  return cut;
}

// The point of points[0..last] nearest to p (the first one on a tie).
std::size_t nearest_point(const std::vector<Eigen::Vector2d> & points, const Eigen::Vector2d & p, std::size_t last)
{
  std::size_t nearest = 0;
  for (std::size_t k = 1; k <= last && k < points.size(); ++k) {
    if ((points[k] - p).squaredNorm() < (points[nearest] - p).squaredNorm()) {
      nearest = k;
    }
  }
  return nearest;
}

// The first of points[0..last] that the fine search's heuristic has closed (as DistanceHeuristic: closer to an
// obstacle than the inscribed radius minus half a cell diagonal); `last` if none. A search that expanded nothing
// failed there: the heuristic found no way from the start to its goal.
std::size_t first_closed(
  const std::vector<Eigen::Vector2d> & points, const dbc::CollisionChecker & fine, std::size_t last)
{
  const dbc::Grid & grid = fine.grid();
  const double min_free = fine.footprint().inscribed_radius() - grid.resolution() * std::sqrt(2.0) / 2.0;
  for (std::size_t k = 0; k <= last && k < points.size(); ++k) {
    const dbc::CellIndex c = grid.world_to_cell(points[k].x(), points[k].y());
    if (grid.contains(c.x, c.y) && fine.distance_field().at(c.x, c.y) < min_free) {
      return k;
    }
  }
  return last;
}

// One route and its subgoal attempts (plan_guided without the reroutes). `routed`: a route was found. `block_at`: set
// if every attempt failed, to the farthest route point that a failed search came closest to (one point further on), or
// for a search that expanded nothing, where its heuristic is closed.
GuidedPlan guide_once(
  HybridAStar & fine, const RouteMap & route_map, const dbg::Pose2 & start, const dbg::Pose2 & goal,
  const RouteGuideParams & params, const PlanLimits & limits, const std::vector<BlockedDisk> & blocked,
  RouteWorkspace * workspace, bool & routed, std::optional<Eigen::Vector2d> & block_at)
{
  GuidedPlan out;
  out.kinematic.error = PlanError::kNoPath;
  block_at.reset();
  routed = false;
  const Eigen::Vector2d & centre = fine.footprint_centre();
  const Route2D route = route_2d(
    route_map, start.transform(centre), goal.transform(centre), route_map.footprint().inscribed_radius(),
    fine.params().cost_weight, blocked, workspace);
  if (route.points.size() < 2) {
    return out;
  }
  routed = true;
  std::vector<dbg::Pose2> poses = route_poses(route, centre, params.heading_window);
  poses.back() = {goal.x, goal.y, dbg::normalize_angle(goal.yaw)};
  std::vector<double> s(route.points.size(), 0.0);
  for (std::size_t i = 1; i < s.size(); ++i) {
    s[i] = s[i - 1] + (route.points[i] - route.points[i - 1]).norm();
  }

  const WindowCut cut = cut_at_window(fine.checker().grid(), route, params.window_margin);
  if (cut.route_in_window) {
    out.route_in_window = true;
    return out;
  }
  std::ptrdiff_t i = cut.subgoal;
  const auto at = [](const std::vector<double> & v, std::ptrdiff_t k) { return v[static_cast<std::size_t>(k)]; };
  // Past the farthest route point (up to its subgoal) a failed search came closest to, or that subgoal.
  std::size_t block = kNone;
  for (int attempt = 0; attempt < params.attempts && i >= 0; ++attempt) {
    while (i >= 0 && at(s, i) >= params.min_subgoal_distance &&
           fine.checker().in_collision(poses[static_cast<std::size_t>(i)])) {
      --i;
    }
    if (i < 0 || at(s, i) < params.min_subgoal_distance) {
      break;
    }
    const auto index = static_cast<std::size_t>(i);
    const dbg::Pose2 subgoal = poses[index];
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
    const std::size_t past =
      result.closest
        ? std::min(nearest_point(route.points, result.closest->transform(centre), index) + 1, route.points.size() - 1)
        : first_closed(route.points, fine.checker(), index);
    block = block == kNone ? past : std::max(block, past);
    out.kinematic = std::move(result);
    if (out.kinematic.error != PlanError::kNoPath && out.kinematic.error != PlanError::kInvalidGoal) {
      return out;  // timeout, cancelled, invalid start: no point in another subgoal
    }
    const double back_to = at(s, i) - params.retry_step;
    while (i >= 0 && at(s, i) > back_to) {
      --i;
    }
  }
  if (block != kNone) {  // every attempt ended in kNoPath (or kInvalidGoal)
    block_at = route.points[block];
  }
  out.kinematic.error = PlanError::kNoPath;
  out.kinematic.path = {};
  return out;
}

}  // namespace

namespace
{

// Whether a deadline or a cancel stops the plan before a reroute (route_2d itself has no check).
std::optional<PlanError> stopped(const PlanLimits & limits)
{
  if (limits.cancelled && limits.cancelled()) {
    return PlanError::kCancelled;
  }
  if (limits.deadline && std::chrono::steady_clock::now() >= *limits.deadline) {
    return PlanError::kTimeout;
  }
  return std::nullopt;
}

}  // namespace

GuidedPlan plan_guided(
  HybridAStar & fine, const RouteMap & route_map, const dbg::Pose2 & start, const dbg::Pose2 & goal,
  const RouteGuideParams & params, const PlanLimits & limits, const std::vector<BlockedDisk> & blocked,
  RouteWorkspace * workspace)
{
  const Eigen::Vector2d & centre = fine.footprint_centre();
  const Eigen::Vector2d start_centre = start.transform(centre);
  const Eigen::Vector2d goal_centre = goal.transform(centre);
  // A disk smaller than a cell diagonal closes at most a cell or two: the next route just passes next to it.
  const double radius = std::max(params.block_radius, route_map.geometry().resolution() * std::sqrt(2.0));
  std::vector<BlockedDisk> all = blocked;
  std::vector<BlockedDisk> added;
  bool dropped_kept = false;
  std::size_t attempts = 0;
  std::size_t expanded = 0;
  for (int reroute = 0;;) {
    bool routed = false;
    std::optional<Eigen::Vector2d> block_at;
    GuidedPlan out = guide_once(fine, route_map, start, goal, params, limits, all, workspace, routed, block_at);
    if (!routed && reroute == 0 && !dropped_kept && !all.empty()) {
      // The kept disks close every route (passages they closed may be all that is left): once more without them.
      all.clear();
      dropped_kept = true;
      continue;
    }
    attempts += out.attempts;
    expanded += out.kinematic.expanded;
    out.attempts = attempts;
    out.kinematic.expanded = expanded;
    out.reroutes = static_cast<std::size_t>(reroute);
    out.dropped_kept = dropped_kept;
    // A passage next to the start or the goal isn't one to route around: blocking it would close them off.
    const auto near_end = [&](const Eigen::Vector2d & p) {
      return (p - start_centre).norm() < radius || (p - goal_centre).norm() < radius;
    };
    if (!block_at || reroute >= params.max_reroutes || near_end(*block_at)) {
      out.blocked = added;
      return out;
    }
    const BlockedDisk disk{*block_at, radius};
    all.push_back(disk);
    added.push_back(disk);  // found by searches that ended in kNoPath: kept even if the next route is stopped
    if (const auto stop = stopped(limits)) {
      out.kinematic.error = *stop;
      out.blocked = added;
      return out;
    }
    ++reroute;
  }
}

}  // namespace delivery_bot_planner
