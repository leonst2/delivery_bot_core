#ifndef DELIVERY_BOT_OCCUPANCY_TRANSFORMS_HPP_
#define DELIVERY_BOT_OCCUPANCY_TRANSFORMS_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <queue>
#include <set>
#include <string>
#include <utility>

namespace delivery_bot_occupancy
{

struct Pose
{
  double x = 0;
  double y = 0;
  double yaw = 0;
};

inline Pose compose(Pose a, Pose b)
{
  const double c = std::cos(a.yaw);
  const double s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.yaw + b.yaw};
}

inline Pose inverse(Pose p)
{
  const double c = std::cos(p.yaw);
  const double s = std::sin(p.yaw);
  return {-c * p.x - s * p.y, s * p.x - c * p.y, -p.yaw};
}

class Transforms
{
public:
  void insert(const std::string & parent, const std::string & child, Pose pose, std::int64_t stamp, bool is_static)
  {
    if (
      parent.empty() || child.empty() || parent == child || !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
      !std::isfinite(pose.yaw)) {
      return;
    }
    auto & edge = edges_[{parent, child}];
    if (is_static) {
      edge.fixed = true;
      edge.samples = {{stamp, pose}};
      return;
    }
    if (edge.fixed) {
      return;
    }
    if (!edge.samples.empty() && stamp < edge.samples.back().stamp - 1'000'000'000LL) {
      edge.samples.clear();
    }
    auto where = std::lower_bound(
      edge.samples.begin(), edge.samples.end(), stamp,
      [](const Sample & sample, std::int64_t time) { return sample.stamp < time; });
    if (where != edge.samples.end() && where->stamp == stamp) {
      where->pose = pose;
    } else {
      edge.samples.insert(where, {stamp, pose});
    }
    while (edge.samples.size() > 2 && edge.samples.back().stamp - edge.samples.front().stamp > 10'000'000'000LL) {
      edge.samples.pop_front();
    }
  }

  bool lookup(
    const std::string & target, const std::string & source, std::int64_t time, std::int64_t tolerance,
    Pose & result) const
  {
    std::queue<std::pair<std::string, Pose>> work;
    std::set<std::string> seen;
    work.push({source, {}});
    seen.insert(source);
    while (!work.empty()) {
      const auto current = work.front();
      work.pop();
      if (current.first == target) {
        result = current.second;
        return true;
      }
      for (const auto & item : edges_) {
        const auto & parent = item.first.first;
        const auto & child = item.first.second;
        const bool from_child = current.first == child;
        if (!from_child && current.first != parent) {
          continue;
        }
        const std::string & next = from_child ? parent : child;
        Pose edge;
        if (seen.count(next) != 0 || !sample(item.second, time, tolerance, edge)) {
          continue;
        }
        seen.insert(next);
        work.emplace(next, compose(from_child ? edge : inverse(edge), current.second));
      }
    }
    return false;
  }

private:
  struct Sample
  {
    std::int64_t stamp;
    Pose pose;
  };
  struct Edge
  {
    bool fixed = false;
    std::deque<Sample> samples;
  };

  static bool sample(const Edge & edge, std::int64_t time, std::int64_t tolerance, Pose & out)
  {
    if (edge.samples.empty()) {
      return false;
    }
    if (edge.fixed || time == 0) {
      out = edge.samples.back().pose;
      return true;
    }
    const auto it = std::lower_bound(
      edge.samples.begin(), edge.samples.end(), time,
      [](const Sample & entry, std::int64_t stamp) { return entry.stamp < stamp; });
    if (it == edge.samples.begin()) {
      if (it->stamp - time > tolerance) {
        return false;
      }
      out = it->pose;
      return true;
    }
    if (it == edge.samples.end()) {
      if (time - edge.samples.back().stamp > tolerance) {
        return false;
      }
      out = edge.samples.back().pose;
      return true;
    }
    const auto before = std::prev(it);
    const double ratio = static_cast<double>(time - before->stamp) / static_cast<double>(it->stamp - before->stamp);
    const double dyaw =
      std::atan2(std::sin(it->pose.yaw - before->pose.yaw), std::cos(it->pose.yaw - before->pose.yaw));
    out = {
      before->pose.x + ratio * (it->pose.x - before->pose.x), before->pose.y + ratio * (it->pose.y - before->pose.y),
      before->pose.yaw + ratio * dyaw};
    return true;
  }

  std::map<std::pair<std::string, std::string>, Edge> edges_;
};

}  // namespace delivery_bot_occupancy

#endif  // DELIVERY_BOT_OCCUPANCY_TRANSFORMS_HPP_
