#pragma once
// How high the floor is around the chameleon, in squares, as the floor node has seen it. On the way between the two: the topic "floor" (PointCloud2 in odom, a row for each y and a column for each x, z NaN where nobody has looked)
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace chameleon {

inline constexpr const char* kFloorTopic = "floor";

struct FloorMap {
  double x = 0.0, y = 0.0, cell = 0.02;  // m, the corner of the first square, and how large they are
  std::size_t wide = 0, high = 0;
  std::vector<float> z;

  [[nodiscard]] std::optional<double> at(double px, double py) const {
    const double column = std::floor((px - x) / cell), row = std::floor((py - y) / cell);
    if (!(column >= 0.0 && row >= 0.0 && column < static_cast<double>(wide) && row < static_cast<double>(high))) return std::nullopt;
    const float height = z[static_cast<std::size_t>(row) * wide + static_cast<std::size_t>(column)];
    return std::isfinite(height) ? std::optional<double>(height) : std::nullopt;
  }

  [[nodiscard]] srf_engine::msgs::PointCloud2 message(double stamp) const {
    srf_engine::msgs::PointCloud2 out;
    out.header.stamp = stamp, out.header.frame_id = "odom", out.width = static_cast<std::uint32_t>(wide), out.height = static_cast<std::uint32_t>(high), out.point_step = 12, out.row_step = out.width * 12;
    for (std::uint32_t i = 0; i < 3; ++i) out.fields.push_back({std::string(1, static_cast<char>('x' + i)), i * 4, srf_engine::msgs::PointField::FLOAT32, 1});
    out.data.resize(z.size() * 12);
    for (std::size_t i = 0; i < z.size(); ++i) {
      const float point[3]{static_cast<float>(x + (static_cast<double>(i % wide) + 0.5) * cell), static_cast<float>(y + (static_cast<double>(i / wide) + 0.5) * cell), z[i]};
      std::memcpy(out.data.data() + i * 12, point, 12);
    }
    return out;
  }

  [[nodiscard]] static std::optional<FloorMap> read(const srf_engine::msgs::PointCloud2& message) {  // only what message() makes
    FloorMap out;
    out.wide = message.width, out.high = message.height;
    if (out.wide < 2 || out.high < 2 || message.point_step != 12 || message.data.size() != out.wide * out.high * 12) return std::nullopt;
    out.z.resize(out.wide * out.high);
    float first[3], last[3];
    std::memcpy(first, message.data.data(), 12), std::memcpy(last, message.data.data() + (out.wide - 1) * 12, 12);
    out.cell = (static_cast<double>(last[0]) - first[0]) / static_cast<double>(out.wide - 1), out.x = first[0] - out.cell / 2.0, out.y = first[1] - out.cell / 2.0;
    if (!(out.cell > 0.001)) return std::nullopt;
    for (std::size_t i = 0; i < out.z.size(); ++i) std::memcpy(&out.z[i], message.data.data() + i * 12 + 8, 4);
    return out;
  }
};

}  // namespace chameleon
