#include "policy/nav_observation.hpp"

#include <algorithm>
#include <cmath>

namespace rl_recycling {
namespace {
constexpr double kSpacing = 0.05;                        // 길을 이 간격으로 고친다
constexpr std::size_t kStride = 6, kAhead = 5;           // 0.30 m 마다 다섯 점
constexpr std::size_t kBins = 36, kBeams = 10;
constexpr float kRangeMin = 0.12F, kRangeMax = 3.5F;      // 이보다 가까운 줄은 빈 줄로 (scan.range_min 은 센서마다 다르다: 시뮬 0.12, 진짜 LDS-03 0.05)

// 꺾은선을 따라 0, 0.05, … (길이 − 0.025 앞까지) 와 끝점
std::vector<srf_nav::Pose2> resample(const std::vector<srf_nav::Pose2>& path) {
  const double length = srf_nav::path_length(path);
  std::vector<srf_nav::Pose2> points;
  std::size_t segment = 1;
  double before = 0.0;  // segment 앞까지의 거리
  for (std::size_t k = 0; static_cast<double>(k) * kSpacing < length - kSpacing / 2.0; ++k) {
    const double along = static_cast<double>(k) * kSpacing;
    for (;; ++segment) {
      const auto &a = path[segment - 1], &b = path[segment];
      const double step = std::hypot(b.x - a.x, b.y - a.y);
      if (along <= before + step || segment + 1 == path.size()) {
        const double t = step > 0.0 ? std::min(1.0, (along - before) / step) : 0.0;
        points.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), 0.0});
        break;
      }
      before += step;
    }
  }
  points.push_back(path.back());
  return points;
}
}  // namespace

std::vector<float> nav_observation(const NavSensors& sensors) {
  std::vector<float> out;
  const auto push = [&out](double value) { out.push_back(static_cast<float>(value)); };
  const auto points = resample(sensors.path);
  const auto distance = [&](const srf_nav::Pose2& p) { return std::hypot(p.x - sensors.pose.x, p.y - sensors.pose.y); };
  const auto nearest = static_cast<std::size_t>(
      std::min_element(points.begin(), points.end(), [&](const auto& a, const auto& b) { return distance(a) < distance(b); }) - points.begin());
  for (std::size_t k = 1; k <= kAhead; ++k) {
    const auto& p = points[std::min(nearest + k * kStride, points.size() - 1)];
    const auto [x, y] = srf_nav::to_robot(sensors.pose, p.x, p.y);
    push(x), push(y);
  }
  for (std::size_t bin = 0; bin < kBins; ++bin) {
    float least = kRangeMax;
    for (std::size_t i = bin * kBeams; i < (bin + 1) * kBeams; ++i)
      if (sensors.ranges.at(i) >= kRangeMin) least = std::min(least, sensors.ranges[i]);  // inf · nan 은 지나간다
    out.push_back(least);
  }
  push(sensors.velocity.linear), push(sensors.velocity.angular), push(sensors.gyro);
  out.insert(out.end(), sensors.previous_action.begin(), sensors.previous_action.end());
  const auto& goal = sensors.path.back();
  const auto [x, y] = srf_nav::to_robot(sensors.pose, goal.x, goal.y);
  const double far = std::hypot(x, y), turn = goal.yaw - sensors.pose.yaw;
  push(far), push(y / std::max(far, 1e-3)), push(x / std::max(far, 1e-3));
  push(std::sin(turn)), push(std::cos(turn));
  push(sensors.holding ? 1.0 : 0.0);
  return out;
}

}  // namespace rl_recycling
