// LiDAR scan cleaning (delivery_bot_core#9): plain C++ without ROS dependencies, so the node and the tests share it.
// A scan goes through six independent stages, each of which can be switched off: range limits, angular masks,
// footprint mask, ground hits, median spike filter and isolated-point removal. The result is a keep flag per beam.

#ifndef DELIVERY_BOT_SCAN_FILTER_SCAN_FILTER_HPP_
#define DELIVERY_BOT_SCAN_FILTER_SCAN_FILTER_HPP_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace delivery_bot_scan_filter
{

/// A sector from `start` counter-clockwise to `end` (rad, lidar frame). A span of 2 pi or more covers everything.
struct AngularMask
{
  double start{0.0};
  double end{0.0};
};

/// Axis-aligned rectangle in base_link.
struct Rectangle
{
  double x_min{-0.085};
  double x_max{0.575};
  double y_min{-0.27};
  double y_max{0.27};
};

struct ScanFilterParams
{
  // Extra range limits on top of the scan's own range_min / range_max (which always apply).
  bool range_enabled{true};
  double min_range{0.0};
  double max_range{std::numeric_limits<double>::infinity()};

  bool masks_enabled{true};
  std::vector<AngularMask> masks;

  // Returns inside the footprint grown by `footprint_padding` are hits on the robot itself. The default is the URDF
  // chassis box (also the default of delivery_bot_collision).
  bool footprint_enabled{true};
  Rectangle footprint;
  double footprint_padding{0.05};

  // A tilted robot tilts the scan plane, and beams hit the ground (delivery_bot_core#69). A return whose height above
  // the ground under base_link, with the base's roll and pitch applied, is below `ground_min_height` is ground. The
  // default is the lower edge of the static map's obstacle band, so a 0.05 m curb is ground too (it is drivable).
  double ground_min_height{0.08};
  bool ground_enabled{true};  // next to median_enabled: no padding between the two flags

  // A beam is a spike when it differs from the median of the valid beams in its window by more than
  // median_abs + median_rel * median.
  bool median_enabled{true};
  int median_window{5};  // beams, odd
  double median_abs{0.10};
  double median_rel{0.03};

  // A beam needs `isolation_min_neighbors` valid beams within +-isolation_window whose points are closer than
  // isolation_distance + isolation_scale * (arc length between the beams).
  bool isolation_enabled{true};
  int isolation_window{2};
  int isolation_min_neighbors{1};
  double isolation_distance{0.15};
  double isolation_scale{3.0};
};

struct ScanGeometry
{
  double angle_min{0.0};
  double angle_increment{0.0};
  double range_min{0.0};
  double range_max{0.0};
};

/// Pose of the lidar in base_link, projected to the plane (z is used for the point cloud and the ground stage), and
/// the tilt of base_link against gravity (rad, roll about x, pitch about y: positive pitch = nose down).
struct SensorPose
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};
  double base_roll{0.0};
  double base_pitch{0.0};
};

struct Point
{
  float x;
  float y;
  float z;
  float intensity;
};

class ScanFilter
{
public:
  explicit ScanFilter(ScanFilterParams params = {});

  /// Throws std::invalid_argument for an even or too small window or a negative tolerance.
  void set_params(ScanFilterParams params);
  [[nodiscard]] const ScanFilterParams & params() const { return params_; }

  /// Sets keep[i] = 1 for hits that pass every enabled stage. Never keeps no-return or invalid beams.
  /// Deterministic: the result only depends on the arguments. Reuses internal buffers, so it doesn't allocate once
  /// they have grown to the scan size.
  void apply(
    const ScanGeometry & geometry, const SensorPose & pose, const std::vector<float> & ranges,
    std::vector<std::uint8_t> & keep);

  /// The kept beams as points in base_link. `intensities` may be empty (intensity 0) or as long as `ranges`.
  static void to_points(
    const ScanGeometry & geometry, const SensorPose & pose, const std::vector<float> & ranges,
    const std::vector<float> & intensities, const std::vector<std::uint8_t> & keep, std::vector<Point> & points);

  /// Unmasked no-return beams as free-only endpoints in base_link.
  void no_return_points(
    const ScanGeometry & geometry, const SensorPose & pose, const std::vector<float> & ranges,
    std::vector<Point> & points) const;

private:
  void median_stage(const ScanGeometry & geometry, const std::vector<float> & ranges);
  void isolation_stage(const ScanGeometry & geometry, const std::vector<float> & ranges);

  ScanFilterParams params_;
  std::vector<std::uint8_t> alive_;
  std::vector<std::uint8_t> next_;
  std::vector<float> window_;
};

}  // namespace delivery_bot_scan_filter

#endif  // DELIVERY_BOT_SCAN_FILTER_SCAN_FILTER_HPP_
