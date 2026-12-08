#ifndef DELIVERY_BOT_OCCUPANCY_GRID_HPP_
#define DELIVERY_BOT_OCCUPANCY_GRID_HPP_

#include <cstdint>
#include <vector>

namespace delivery_bot_occupancy
{

struct GridParameters
{
  int width = 400;
  int height = 400;
  double resolution = 0.05;
  double max_range = 10.0;
  float hit = 0.85F;
  float miss = -0.4F;
  float min_odds = -2.0F;
  float max_odds = 1.0F;
};

struct Point
{
  double x;
  double y;
};

class Grid
{
public:
  Grid(GridParameters params, bool rolling, int origin_x = 0, int origin_y = 0);
  void center(double x, double y);
  void update(Point origin, const std::vector<Point> & hits, bool free_only = false);
  [[nodiscard]] std::vector<std::int8_t> cells() const;
  [[nodiscard]] int origin_x() const { return origin_x_; }
  [[nodiscard]] int origin_y() const { return origin_y_; }
  [[nodiscard]] const GridParameters & params() const { return params_; }

private:
  struct Cell
  {
    float odds = 0.0F;
    std::uint32_t stamp = 0;
    std::uint8_t pending = 0;
    bool observed = false;
  };
  [[nodiscard]] std::size_t index(int x, int y) const;
  [[nodiscard]] bool inside(int x, int y) const;
  void clear_region(int left, int bottom, int right, int top);
  void mark(int x, int y, bool hit);
  void ray(Point start, Point end, bool hit);

  GridParameters params_;
  bool rolling_;
  int origin_x_;
  int origin_y_;
  std::uint32_t stamp_ = 0;
  std::vector<Cell> grid_;
  std::vector<std::size_t> touched_;
};

}  // namespace delivery_bot_occupancy

#endif  // DELIVERY_BOT_OCCUPANCY_GRID_HPP_
