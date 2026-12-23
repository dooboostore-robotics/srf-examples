#include "scan_match.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace physical_ai::twin {

using srf_engine::msgs::LaserScan;
using srf_engine::msgs::Pose2D;

namespace {
using Point = ScanMatcher::Point;

std::vector<Point> points(const LaserScan& scan, double lidar_x) {
  std::vector<Point> out;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i], a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    if (std::isfinite(r) && r > 0.35) out.push_back({lidar_x + r * std::cos(a), r * std::sin(a)});  // 0.35 m 안은 제 팔
  }
  return out;
}

// 지도: 첫 스캔들의 거리 중앙값 + 이웃 다섯 점으로 맞춘 법선
std::vector<Point> make_map(const sim::Track<LaserScan>& scans, std::size_t count, double lidar_x) {
  LaserScan middle = scans.front().second;
  for (std::size_t i = 0; i < middle.ranges.size(); ++i) {
    std::vector<float> ranges;
    for (std::size_t k = 0; k < count; ++k)
      if (i < scans[k].second.ranges.size() && std::isfinite(scans[k].second.ranges[i])) ranges.push_back(scans[k].second.ranges[i]);
    if (ranges.empty()) continue;
    std::sort(ranges.begin(), ranges.end());
    middle.ranges[i] = ranges[ranges.size() / 2];
  }
  const auto raw = points(middle, lidar_x);
  std::vector<Point> map;
  const std::size_t n = raw.size();
  for (std::size_t i = 0; i < n; ++i) {
    double mx = 0, my = 0, xx = 0, xy = 0, yy = 0;
    std::array<Point, 5> near;
    for (std::size_t k = 0; k < 5; ++k) near[k] = raw[(i + n + k - 2) % n], mx += near[k].x / 5, my += near[k].y / 5;
    for (const Point& p : near) xx += (p.x - mx) * (p.x - mx), xy += (p.x - mx) * (p.y - my), yy += (p.y - my) * (p.y - my);
    const double along = 0.5 * std::atan2(2 * xy, xx - yy), c = std::cos(along), s = std::sin(along);
    if (s * s * xx - 2 * s * c * xy + c * c * yy > 5 * 0.01 * 0.01) continue;  // 모서리
    map.push_back({mx, my, -s, c});
  }
  return map;
}

bool solve3(double a[3][4]) {  // 대칭 양정치 3x3, 해는 a[i][3]
  for (int i = 0; i < 3; ++i) {
    if (std::abs(a[i][i]) < 1e-6) return false;
    for (int k = 0; k < 3; ++k) {
      if (k == i) continue;
      const double f = a[k][i] / a[i][i];
      for (int j = i; j < 4; ++j) a[k][j] -= f * a[i][j];
    }
  }
  for (int i = 0; i < 3; ++i) a[i][3] /= a[i][i];
  return true;
}

std::optional<Pose2D> match(const std::vector<Point>& map, const std::vector<Point>& scan, Pose2D pose) {
  for (int iteration = 0; iteration < 30; ++iteration) {
    const double c = std::cos(pose.theta), s = std::sin(pose.theta), reach = iteration < 5 ? 0.25 : 0.05;
    double a[3][4] = {};
    int used = 0;
    for (const Point& p : scan) {
      const double x = c * p.x - s * p.y + pose.x, y = s * p.x + c * p.y + pose.y;
      const Point* best = nullptr;
      double least = reach * reach;
      for (const Point& q : map)
        if (const double d = (q.x - x) * (q.x - x) + (q.y - y) * (q.y - y); d < least) least = d, best = &q;
      if (best == nullptr) continue;
      const double error = best->nx * (x - best->x) + best->ny * (y - best->y);
      const double j[3] = {best->nx, best->ny, -best->nx * (s * p.x + c * p.y) + best->ny * (c * p.x - s * p.y)};
      for (int i = 0; i < 3; ++i) {
        for (int k = 0; k < 3; ++k) a[i][k] += j[i] * j[k];
        a[i][3] -= j[i] * error;
      }
      ++used;
    }
    if (used < 60 || !solve3(a)) return std::nullopt;
    pose.x += a[0][3], pose.y += a[1][3], pose.theta += a[2][3];
    if (iteration > 5 && std::abs(a[0][3]) + std::abs(a[1][3]) + std::abs(a[2][3]) < 1e-6) break;
  }
  return pose;
}
}  // namespace

ScanMatcher::ScanMatcher(const sim::Track<LaserScan>& map, double lidar_x) : lidar_x_(lidar_x), map_(make_map(map, map.size(), lidar_x)) {}

std::optional<Pose2D> ScanMatcher::match(const LaserScan& scan) {
  const auto pose = twin::match(map_, points(scan, lidar_x_), last_);
  if (pose) last_ = *pose;
  return pose;
}

sim::Track<Pose2D> scan_poses(const sim::Track<LaserScan>& scans, double lidar_x) {
  sim::Track<Pose2D> out;
  if (scans.size() < 10) return out;
  ScanMatcher matcher({scans.begin(), scans.begin() + 10}, lidar_x);  // 첫 1 초
  for (const auto& [time, scan] : scans)
    if (const auto pose = matcher.match(scan)) out.emplace_back(time, *pose);
  return out;
}

}  // namespace physical_ai::twin
