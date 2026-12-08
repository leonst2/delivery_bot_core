#include "delivery_bot_stereo/stereo.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <tuple>

namespace delivery_bot_stereo
{
namespace
{

constexpr float kNan = std::numeric_limits<float>::quiet_NaN();

void validate(const Camera & c)
{
  if (c.width <= 0 || c.height <= 0 || c.k[0] <= 0 || c.k[4] <= 0 || c.p[0] <= 0 || c.p[5] <= 0) {
    throw std::invalid_argument("invalid camera dimensions or focal length");
  }
  for (const auto & a : {c.k, c.r}) {
    for (const double v : a) {
      if (!std::isfinite(v)) {
        throw std::invalid_argument("non-finite camera matrix");
      }
    }
  }
  for (const double v : c.p) {
    if (!std::isfinite(v)) {
      throw std::invalid_argument("non-finite projection matrix");
    }
  }
  if (!c.d.empty() && c.d.size() != 5) {
    throw std::invalid_argument("only plumb_bob distortion with five coefficients is supported");
  }
  for (const double v : c.d) {
    if (!std::isfinite(v)) {
      throw std::invalid_argument("non-finite distortion coefficient");
    }
  }
  Eigen::Matrix3d rotation;
  for (int i = 0; i < 9; ++i) {
    rotation(i / 3, i % 3) = c.r[static_cast<std::size_t>(i)];
  }
  if (
    !(rotation * rotation.transpose()).isApprox(Eigen::Matrix3d::Identity(), 1e-5) ||
    std::abs(rotation.determinant() - 1.0) > 1e-5 || std::abs(c.p[1]) > 1e-9 || std::abs(c.p[4]) > 1e-9 ||
    std::abs(c.p[7]) > 1e-9 || std::abs(c.p[8]) > 1e-9 || std::abs(c.p[9]) > 1e-9 || std::abs(c.p[10] - 1.0) > 1e-9 ||
    std::abs(c.p[11]) > 1e-9) {
    throw std::invalid_argument("invalid rectification rotation or projection matrix");
  }
}

int popcount(std::uint32_t x)
{
  static const auto counts = [] {
    std::array<std::uint8_t, 65536> table{};
    for (std::size_t i = 1; i < table.size(); ++i) {
      table[i] = static_cast<std::uint8_t>(table[i >> 1] + (i & 1));
    }
    return table;
  }();
  return counts[x & 0xffffU] + counts[x >> 16];
}

std::vector<std::uint32_t> census(const std::vector<std::uint8_t> & image, int width, int height)
{
  std::vector<std::uint32_t> out(image.size());
  for (int y = 2; y < height - 2; ++y) {
    for (int x = 2; x < width - 2; ++x) {
      const auto center = image[static_cast<std::size_t>(y) * width + x];
      std::uint32_t bits = 0;
      for (int dy = -2; dy <= 2; ++dy) {
        for (int dx = -2; dx <= 2; ++dx) {
          if (dx != 0 || dy != 0) {
            bits = (bits << 1) |
                   static_cast<std::uint32_t>(image[static_cast<std::size_t>(y + dy) * width + x + dx] < center);
          }
        }
      }
      out[static_cast<std::size_t>(y) * width + x] = bits;
    }
  }
  return out;
}

}  // namespace

std::vector<Pixel> rectification_map(const Camera & c)
{
  validate(c);
  const double k1 = c.d.empty() ? 0 : c.d[0];
  const double k2 = c.d.empty() ? 0 : c.d[1];
  const double p1 = c.d.empty() ? 0 : c.d[2];
  const double p2 = c.d.empty() ? 0 : c.d[3];
  const double k3 = c.d.empty() ? 0 : c.d[4];
  std::vector<Pixel> map(static_cast<std::size_t>(c.width) * c.height, {kNan, kNan});
  for (int y = 0; y < c.height; ++y) {
    for (int x = 0; x < c.width; ++x) {
      const double u = (x - c.p[2]) / c.p[0];
      const double v = (y - c.p[6]) / c.p[5];
      // R transforms original optical rays to rectified rays; invert it by transposition.
      const double rx = c.r[0] * u + c.r[3] * v + c.r[6];
      const double ry = c.r[1] * u + c.r[4] * v + c.r[7];
      const double rz = c.r[2] * u + c.r[5] * v + c.r[8];
      if (rz <= 0) {
        continue;
      }
      const double nx = rx / rz;
      const double ny = ry / rz;
      const double r2 = nx * nx + ny * ny;
      const double radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
      const double xd = nx * radial + 2 * p1 * nx * ny + p2 * (r2 + 2 * nx * nx);
      const double yd = ny * radial + p1 * (r2 + 2 * ny * ny) + 2 * p2 * nx * ny;
      map[static_cast<std::size_t>(y) * c.width + x] = {
        static_cast<float>(c.k[0] * xd + c.k[1] * yd + c.k[2]), static_cast<float>(c.k[4] * yd + c.k[5])};
    }
  }
  return map;
}

std::vector<std::uint8_t> rectification_validity(const Camera & c, const std::vector<Pixel> & map, int radius)
{
  validate(c);
  if (radius < 0 || map.size() != static_cast<std::size_t>(c.width) * c.height) {
    throw std::invalid_argument("invalid rectification validity parameters");
  }
  const int stride = c.width + 1;
  std::vector<int> integral(static_cast<std::size_t>(stride) * (c.height + 1), 0);
  for (int y = 0; y < c.height; ++y) {
    int row = 0;
    for (int x = 0; x < c.width; ++x) {
      const auto & p = map[static_cast<std::size_t>(y) * c.width + x];
      row += static_cast<int>(
        !std::isfinite(p.x) || !std::isfinite(p.y) || p.x < 0 || p.y < 0 || p.x > static_cast<float>(c.width - 1) ||
        p.y > static_cast<float>(c.height - 1));
      integral[static_cast<std::size_t>(y + 1) * stride + x + 1] =
        integral[static_cast<std::size_t>(y) * stride + x + 1] + row;
    }
  }
  std::vector<std::uint8_t> valid(map.size(), 0);
  for (int y = radius; y < c.height - radius; ++y) {
    for (int x = radius; x < c.width - radius; ++x) {
      const int x0 = x - radius;
      const int y0 = y - radius;
      const int x1 = x + radius + 1;
      const int y1 = y + radius + 1;
      const int invalid =
        integral[static_cast<std::size_t>(y1) * stride + x1] - integral[static_cast<std::size_t>(y0) * stride + x1] -
        integral[static_cast<std::size_t>(y1) * stride + x0] + integral[static_cast<std::size_t>(y0) * stride + x0];
      valid[static_cast<std::size_t>(y) * c.width + x] = static_cast<std::uint8_t>(invalid == 0);
    }
  }
  return valid;
}

std::vector<std::uint8_t> rectify_gray(
  const std::vector<std::uint8_t> & rgb, int step, const Camera & c, const std::vector<Pixel> & map)
{
  validate(c);
  if (
    step < c.width * 3 || rgb.size() < static_cast<std::size_t>(step) * c.height ||
    map.size() != static_cast<std::size_t>(c.width) * c.height) {
    throw std::invalid_argument("invalid rgb8 image or rectification map");
  }
  std::vector<std::uint8_t> gray(static_cast<std::size_t>(c.width) * c.height, 0);
  const auto intensity = [&](int x, int y) {
    const auto i = static_cast<std::size_t>(y) * step + static_cast<std::size_t>(x) * 3;
    return (77 * rgb[i] + 150 * rgb[i + 1] + 29 * rgb[i + 2]) / 256.0;
  };
  for (std::size_t i = 0; i < map.size(); ++i) {
    const double x = map[i].x;
    const double y = map[i].y;
    if (!std::isfinite(x) || !std::isfinite(y) || x < 0 || y < 0 || x > c.width - 1 || y > c.height - 1) {
      continue;
    }
    const int x0 = static_cast<int>(x);
    const int y0 = static_cast<int>(y);
    const int x1 = std::min(x0 + 1, c.width - 1);
    const int y1 = std::min(y0 + 1, c.height - 1);
    const double dx = x - x0;
    const double dy = y - y0;
    const double value = (1 - dy) * ((1 - dx) * intensity(x0, y0) + dx * intensity(x1, y0)) +
                         dy * ((1 - dx) * intensity(x0, y1) + dx * intensity(x1, y1));
    gray[i] = static_cast<std::uint8_t>(std::lround(value));
  }
  return gray;
}

std::vector<float> match(  // NOLINT(readability-function-cognitive-complexity)
  const std::vector<std::uint8_t> & left, const std::vector<std::uint8_t> & right, int width, int height,
  const MatcherParams & params)
{
  if (
    width <= 0 || height <= 0 || left.size() != static_cast<std::size_t>(width) * height ||
    right.size() != left.size() || params.max_disparity < 4 || params.max_disparity >= width || params.radius < 1 ||
    params.radius > 15 || params.radius * 2 + 5 >= height || params.uniqueness < 0 || params.uniqueness > 100 ||
    !std::isfinite(params.consistency) || params.consistency < 0 || !std::isfinite(params.max_cost) ||
    params.max_cost < 0 || params.max_cost > 24) {
    throw std::invalid_argument("invalid stereo image or matcher parameters");
  }
  const auto lc = census(left, width, height);
  const auto rc = census(right, width, height);
  const std::size_t size = left.size();
  const int inf = std::numeric_limits<int>::max() / 4;
  std::vector<int> best(size, inf);
  std::vector<int> second(size, inf);
  std::vector<int> third(size, inf);
  std::vector<int> fourth(size, inf);
  std::vector<int> best_right(size, inf);
  std::vector<int> right_d(size, 0);
  std::vector<int> best_d(size, 0);
  std::vector<int> second_d(size, 0);
  std::vector<int> third_d(size, 0);
  std::vector<int> fourth_d(size, 0);
  std::vector<int> prior(size, inf);
  std::vector<int> before(size, inf);
  std::vector<int> after(size, inf);
  std::vector<int> horizontal(size, 0);
  const int border = params.radius + 2;
  const int window = 2 * params.radius + 1;
  for (int d = 1; d <= params.max_disparity; ++d) {
    std::fill(horizontal.begin(), horizontal.end(), 0);
    for (int y = 2; y < height - 2; ++y) {
      int sum = 0;
      for (int x = d + 2; x < width - 2; ++x) {
        const auto i = static_cast<std::size_t>(y) * width + x;
        sum += popcount(lc[i] ^ rc[i - static_cast<std::size_t>(d)]);
        if (x >= d + 2 + window) {
          const auto old = i - static_cast<std::size_t>(window);
          sum -= popcount(lc[old] ^ rc[old - static_cast<std::size_t>(d)]);
        }
        if (x >= d + 2 + window - 1) {
          horizontal[i - static_cast<std::size_t>(params.radius)] = sum;
        }
      }
    }
    for (int x = d + border; x < width - border; ++x) {
      int sum = 0;
      for (int y = 2; y < height - 2; ++y) {
        const auto i = static_cast<std::size_t>(y) * width + x;
        sum += horizontal[i];
        if (y >= 2 + window) {
          sum -= horizontal[i - static_cast<std::size_t>(window) * width];
        }
        if (y < 2 + window - 1) {
          continue;
        }
        const auto center = i - static_cast<std::size_t>(params.radius) * width;
        const auto ri = center - static_cast<std::size_t>(d);
        if (best_d[center] == d - 1) {
          after[center] = sum;
        }
        if (sum < best[center]) {
          fourth[center] = third[center];
          fourth_d[center] = third_d[center];
          third[center] = second[center];
          third_d[center] = second_d[center];
          second[center] = best[center];
          second_d[center] = best_d[center];
          best[center] = sum;
          best_d[center] = d;
          before[center] = prior[center];
          after[center] = inf;
        } else if (sum < second[center]) {
          fourth[center] = third[center];
          fourth_d[center] = third_d[center];
          third[center] = second[center];
          third_d[center] = second_d[center];
          second[center] = sum;
          second_d[center] = d;
        } else if (sum < third[center]) {
          fourth[center] = third[center];
          fourth_d[center] = third_d[center];
          third[center] = sum;
          third_d[center] = d;
        } else if (sum < fourth[center]) {
          fourth[center] = sum;
          fourth_d[center] = d;
        }
        prior[center] = sum;
        if (sum < best_right[ri]) {
          best_right[ri] = sum;
          right_d[ri] = d;
        }
      }
    }
  }
  std::vector<float> result(size, kNan);
  for (int y = border; y < height - border; ++y) {
    for (int x = border; x < width - border; ++x) {
      const auto i = static_cast<std::size_t>(y) * width + x;
      const int d = best_d[i];
      int alternative = inf;
      if (std::abs(second_d[i] - d) > 1) {
        alternative = second[i];
      } else if (std::abs(third_d[i] - d) > 1) {
        alternative = third[i];
      } else if (std::abs(fourth_d[i] - d) > 1) {
        alternative = fourth[i];
      }
      if (
        d == 0 || x - d < border || alternative == inf ||
        static_cast<float>(best[i]) > params.max_cost * static_cast<float>(window) * static_cast<float>(window) ||
        (alternative - best[i]) * 100 <= params.uniqueness * std::max(best[i], 1) ||
        static_cast<float>(std::abs(d - right_d[i - static_cast<std::size_t>(d)])) > params.consistency) {
        continue;
      }
      auto refined = static_cast<float>(d);
      if (before[i] != inf && after[i] != inf) {
        const double denominator = 2.0 * (before[i] + after[i] - 2 * best[i]);
        if (denominator > 0) {
          refined += static_cast<float>(std::clamp((before[i] - after[i]) / denominator, -0.5, 0.5));
        }
      }
      result[i] = refined;
    }
  }
  return result;
}

std::vector<Eigen::Vector3f> point_cloud(
  const std::vector<float> & disparity, const Camera & left, const Camera & right,
  const Eigen::Isometry3d & base_from_left, double voxel_size, double ground_max_z, double max_depth)
{
  validate(left);
  validate(right);
  if (
    left.width != right.width || left.height != right.height ||
    disparity.size() != static_cast<std::size_t>(left.width) * left.height || std::abs(left.p[0] - right.p[0]) > 1e-6 ||
    std::abs(left.p[5] - right.p[5]) > 1e-6 || std::abs(left.p[6] - right.p[6]) > 1e-6 || voxel_size <= 0 ||
    max_depth <= 0) {
    throw std::invalid_argument("invalid stereo calibration or cloud parameters");
  }
  const double baseline = left.p[3] / left.p[0] - right.p[3] / right.p[0];
  if (!(baseline > 0)) {
    throw std::invalid_argument("stereo baseline must be positive");
  }
  Eigen::Matrix3d r;
  for (int i = 0; i < 9; ++i) {
    r(i / 3, i % 3) = left.r[static_cast<std::size_t>(i)];
  }
  std::set<std::tuple<long long, long long, long long>> voxels;
  std::vector<Eigen::Vector3f> points;
  for (int y = 0; y < left.height; ++y) {
    for (int x = 0; x < left.width; ++x) {
      const float d = disparity[static_cast<std::size_t>(y) * left.width + x];
      const double corrected = d - left.p[2] + right.p[2];
      if (!std::isfinite(corrected) || corrected <= 0) {
        continue;
      }
      const double z = left.p[0] * baseline / corrected;
      if (z > max_depth) {
        continue;
      }
      const Eigen::Vector3d rectified((x - left.p[2]) * z / left.p[0], (y - left.p[6]) * z / left.p[5], z);
      const Eigen::Vector3d p = base_from_left * (r.transpose() * rectified);
      if (!p.allFinite() || p.z() <= ground_max_z) {
        continue;
      }
      const Eigen::Vector3f output = p.cast<float>();
      const auto key = std::make_tuple(
        static_cast<long long>(std::floor(output.x() / voxel_size)),
        static_cast<long long>(std::floor(output.y() / voxel_size)),
        static_cast<long long>(std::floor(output.z() / voxel_size)));
      if (voxels.insert(key).second) {
        points.push_back(output);
      }
    }
  }
  return points;
}

}  // namespace delivery_bot_stereo
