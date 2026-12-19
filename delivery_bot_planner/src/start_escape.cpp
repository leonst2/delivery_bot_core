#include "delivery_bot_planner/start_escape.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "delivery_bot_costmap/layers.hpp"

namespace delivery_bot_planner
{

namespace dbc = delivery_bot_collision;
namespace dbg = delivery_bot_geometry;

bool forbidden_zone(int code, const std::vector<int> & allowed)
{
  return code != delivery_bot_costmap::kZoneNoData && std::find(allowed.begin(), allowed.end(), code) == allowed.end();
}

StartContact classify_start(
  const dbc::CollisionChecker & checker, const dbg::Pose2 & start, const dbc::Grid * zones,
  const std::vector<int> & allowed)
{
  if (zones != nullptr && !delivery_bot_costmap::same_geometry(checker.grid(), *zones)) {
    zones = nullptr;  // a zone window that doesn't match the costmap (yet) can't classify its cells
  }
  const dbc::Contacts contacts = checker.contacts(start);
  StartContact out;
  out.outside = contacts.outside;
  for (const dbc::CellIndex & cell : contacts.cells) {
    const bool zone = zones != nullptr && forbidden_zone(zones->at(cell.x, cell.y), allowed);
    (zone ? out.zone_cells : out.obstacle_cells).push_back(cell);
  }
  return out;
}

std::vector<dbc::CellIndex> escape_cells(
  const dbc::CollisionChecker & checker, const dbg::Pose2 & start, const dbc::Grid * zones,
  const std::vector<int> & allowed, double band)
{
  std::vector<dbc::CellIndex> out;
  if (zones == nullptr || !delivery_bot_costmap::same_geometry(checker.grid(), *zones)) {
    return out;
  }
  for (const dbc::CellIndex & cell : checker.contacts(start, band).cells) {
    if (forbidden_zone(zones->at(cell.x, cell.y), allowed)) {
      out.push_back(cell);
    }
  }
  return out;
}

std::shared_ptr<const dbc::CollisionChecker> exempt_cells(
  const dbc::CollisionChecker & checker, const std::vector<dbc::CellIndex> & cells)
{
  // Free for the rule, and as expensive as the costmap's inflation next to an obstacle (at most 99).
  const auto cost = static_cast<std::int8_t>(std::clamp(checker.params().rule.occupied_threshold - 1, 0, 99));
  dbc::Grid grid = checker.grid();
  for (const dbc::CellIndex & cell : cells) {
    grid.set(cell.x, cell.y, cost);
  }
  return std::make_shared<const dbc::CollisionChecker>(std::move(grid), checker.footprint(), checker.params());
}

namespace
{

std::string cell_text(const dbc::CellIndex & cell, const dbc::Grid & costs, const dbc::Grid * zones)
{
  const Eigen::Vector2d c = costs.cell_center(cell.x, cell.y);
  std::array<char, 96> text{};
  if (zones != nullptr && delivery_bot_costmap::same_geometry(costs, *zones)) {
    std::snprintf(
      text.data(), text.size(), "(%.2f, %.2f) cost %d zone %d", c.x(), c.y(), costs.at(cell.x, cell.y),
      zones->at(cell.x, cell.y));
  } else {
    std::snprintf(text.data(), text.size(), "(%.2f, %.2f) cost %d", c.x(), c.y(), costs.at(cell.x, cell.y));
  }
  return text.data();
}

}  // namespace

std::string describe(const StartContact & contact, const dbc::Grid & costs, const dbc::Grid * zones)
{
  std::string out;
  const auto add = [&out](const std::string & part) { out += (out.empty() ? "" : ", ") + part; };
  if (!contact.obstacle_cells.empty()) {
    add(
      std::to_string(contact.obstacle_cells.size()) + " obstacle cell(s), first at " +
      cell_text(contact.obstacle_cells.front(), costs, zones));
  }
  if (!contact.zone_cells.empty()) {
    add(
      std::to_string(contact.zone_cells.size()) + " forbidden zone cell(s), first at " +
      cell_text(contact.zone_cells.front(), costs, zones));
  }
  if (contact.outside) {
    add("outside the map");
  }
  if (zones == nullptr || !delivery_bot_costmap::same_geometry(costs, *zones)) {
    add("no zone layer matching the costmap");
  }
  return out;
}

}  // namespace delivery_bot_planner
