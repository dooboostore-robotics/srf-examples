#include "formation/free_space.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>

#include "srf_map/nodes/map_marker_node.hpp"

namespace snake_formation {

namespace {
using srf_engine::msgs::Point;
using srf_engine::msgs::Pose2D;

constexpr double kBeside = 0.54;  // 다른 로봇의 옆을 지나는 거리: 가운데에서 가운데 (m)
constexpr double kTouch = 0.35;   // 이보다 가까우면 서로의 몸이 닿을 수 있다: 뒤끝 0.20 + 옆 0.13 (m)
constexpr double kFoot = 0.2;     // 지도에 없는 물체는 라이다가 보는 것보다 이만큼 넓다고 본다 (m): 의자는 가운데 기둥만 보이고 낮게 퍼진 발은 안 보인다
constexpr double kOnWall = 0.2;   // 벽에서 이 안에 보이는 것은 지도의 벽이다 (m)
constexpr double kBody = 0.35;    // 이 안의 장애물은 그 로봇의 몸이다 (m)
constexpr double kInf = std::numeric_limits<double>::infinity();
}  // namespace

FreeSpace::FreeSpace(const srf_engine::msgs::OccupancyGrid& map, const srf_engine::msgs::MapMarkers& markers) {
  x0_ = map.info.origin.position.x, y0_ = map.info.origin.position.y;
  width_ = static_cast<int>(map.info.width * map.info.resolution / kCell), height_ = static_cast<int>(map.info.height * map.info.resolution / kCell);
  walls_ = distances(map.info, [&](int x, int y) {
    const int cell = map.data[static_cast<std::size_t>(y) * map.info.width + static_cast<std::size_t>(x)];
    if (cell < 0 || cell > 50) return true;  // 모르는 칸 · 벽
    const double px = x0_ + (x + 0.5) * map.info.resolution, py = y0_ + (y + 0.5) * map.info.resolution;
    return std::any_of(markers.zones.begin(), markers.zones.end(), [&](const auto& zone) { return (zone.kind == "keepout" || zone.kind == "island") && srf_map::zone_contains(zone, px, py); }) ||
           std::any_of(markers.markers.begin(), markers.markers.end(), [&](const auto& marker) {
             return marker.kind == "charger" && std::hypot(marker.pose.position.x - px, marker.pose.position.y - py) < map.info.resolution;  // 충전하는 로봇의 자리. 가운데만: 거기 선 로봇은 어느 쪽으로든 나온다
           });
  });
  clearance_ = walls_;
}

std::vector<double> FreeSpace::distances(const srf_engine::msgs::MapMetaData& grid, const std::function<bool(int, int)>& closed) const {
  const double resolution = grid.resolution;
  const int w = static_cast<int>(grid.width), h = static_cast<int>(grid.height);
  std::vector<double> far(static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
  const auto at = [&far, w](int x, int y) -> double& { return far[static_cast<std::size_t>(y * w + x)]; };
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) at(x, y) = closed(x, y) ? 0.0 : kInf;
  // 두 번 훑는다: 왼쪽 아래에서, 오른쪽 위에서
  const auto sweep = [&](int x, int y, const std::array<std::array<int, 2>, 4>& near) {
    for (const auto& [dx, dy] : near)
      if (x + dx >= 0 && x + dx < w && y + dy >= 0 && y + dy < h) at(x, y) = std::min(at(x, y), at(x + dx, y + dy) + std::hypot(dx, dy) * resolution);
  };
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) sweep(x, y, {{{-1, 0}, {0, -1}, {-1, -1}, {1, -1}}});
  for (int y = h - 1; y >= 0; --y)
    for (int x = w - 1; x >= 0; --x) sweep(x, y, {{{1, 0}, {0, 1}, {1, 1}, {-1, 1}}});
  std::vector<double> out(static_cast<std::size_t>(width_ * height_), kInf);
  for (int cell = 0; cell < width_ * height_; ++cell) {
    const Point p = center(cell);
    const int x = static_cast<int>(std::floor((p.x - grid.origin.position.x) / resolution)), y = static_cast<int>(std::floor((p.y - grid.origin.position.y) / resolution));
    if (x >= 0 && x < w && y >= 0 && y < h) out[static_cast<std::size_t>(cell)] = at(x, y);
  }
  return out;
}

void FreeSpace::see(const srf_engine::msgs::OccupancyGrid& costmap, const std::vector<Pose2D>& robots) {
  if (costmap.data.size() != static_cast<std::size_t>(costmap.info.width) * costmap.info.height) return;
  const auto& info = costmap.info;
  const auto far_from = [&](bool wall) {  // 지도의 벽으로 보이는 것 · 지도에 없는 것까지
    return distances(info, [&](int x, int y) {
      if (costmap.data[static_cast<std::size_t>(y) * info.width + static_cast<std::size_t>(x)] != 100) return false;
      const double px = info.origin.position.x + (x + 0.5) * info.resolution, py = info.origin.position.y + (y + 0.5) * info.resolution;
      if ((walls_[static_cast<std::size_t>(cell_of(px, py))] < kOnWall) != wall) return false;
      return std::none_of(robots.begin(), robots.end(), [&](const Pose2D& robot) { return std::hypot(robot.x - px, robot.y - py) < kBody; });
    });
  };
  const auto wall = far_from(true), thing = far_from(false);
  for (std::size_t i = 0; i < clearance_.size(); ++i) clearance_[i] = std::min({walls_[i], wall[i], std::max(thing[i] - kFoot, thing[i] * 0.01)});  // 발 위에 서 있어도 멀어지는 쪽은 안다
}

Point FreeSpace::center(int cell) const { return {x0_ + (cell % width_ + 0.5) * kCell, y0_ + (cell / width_ + 0.5) * kCell, 0.0}; }

int FreeSpace::cell_of(double x, double y) const {
  return std::clamp(static_cast<int>((y - y0_) / kCell), 0, height_ - 1) * width_ + std::clamp(static_cast<int>((x - x0_) / kCell), 0, width_ - 1);
}

bool FreeSpace::straight(const Pose2D& from, const Pose2D& to, const std::vector<Pose2D>& others) const {
  const double length = std::hypot(to.x - from.x, to.y - from.y), wall = std::min(kSafe - 0.05, clearance(cell_of(from.x, from.y)));  // 0.05: 격자의 반 칸
  for (double gone = 0.05; gone <= length; gone += 0.05) {
    const double x = from.x + (to.x - from.x) * gone / length, y = from.y + (to.y - from.y) * gone / length;
    if (clearance(cell_of(x, y)) < wall) return false;
    if (std::any_of(others.begin(), others.end(), [&](const Pose2D& other) {
          const double now = std::hypot(other.x - from.x, other.y - from.y);
          const bool leaves = std::hypot(other.x - to.x, other.y - to.y) > now;
          return std::hypot(other.x - x, other.y - y) < std::min(kBeside - 0.03, leaves ? std::max(now - 0.01, std::min(now - 0.001, kTouch)) : now - 0.001);  // 0.01: 격자 길의 첫 칸은 몇 mm 가까울 수 있다. 크게 주면 걸음마다 다가간다
        })) return false;
  }
  return true;
}

std::vector<Point> FreeSpace::way(const Pose2D& from, const Pose2D& to, const std::vector<Pose2D>& others, double near) const {
  const Ways out = ways(cell_of(from.x, from.y), others);
  const auto far = [&](int cell) { return std::hypot(to.x - center(cell).x, to.y - center(cell).y); };
  int end = -1;
  for (int cell = 0; cell < cells(); ++cell)
    if (far(cell) < near && std::isfinite(out.cost[static_cast<std::size_t>(cell)]) && (end < 0 || far(cell) < far(end))) end = cell;
  std::vector<Point> way;
  for (int cell = end; cell >= 0; cell = out.from[static_cast<std::size_t>(cell)]) way.push_back(center(cell));
  std::reverse(way.begin(), way.end());
  return way;
}

double FreeSpace::length(const Pose2D& from, const Pose2D& to) const {
  const auto points = way(from, to, {}, 0.3);
  if (points.empty()) return kInf;
  double length = std::hypot(to.x - points.back().x, to.y - points.back().y);
  for (std::size_t i = 1; i < points.size(); ++i) length += std::hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
  return length;
}

std::optional<FreeSpace::Route> FreeSpace::toward(const Pose2D& from, const Pose2D& to, double reach, const std::vector<Pose2D>& others, double near) const {
  if (std::hypot(from.x - to.x, from.y - to.y) <= reach && straight(from, to, others)) return Route{to, {{to.x, to.y, 0.0}}};
  auto points = way(from, to, others, near);
  std::optional<Pose2D> farthest;
  double gone = 0.0;
  for (std::size_t i = 1; i < points.size() && gone < reach; ++i) {
    gone += std::hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
    const Point& before = points[i < 3 ? 0 : i - 3];  // 한 칸은 45 도씩 꺾인다: 세 칸으로 방향을 본다
    const Pose2D at{points[i].x, points[i].y, std::atan2(points[i].y - before.y, points[i].x - before.x)};
    if (straight(from, at, others)) farthest = at;
  }
  if (!farthest) return std::nullopt;
  return Route{*farthest, std::move(points)};
}

FreeSpace::Ways FreeSpace::ways(int start, const std::vector<Pose2D>& others) const {
  Ways out{std::vector<double>(clearance_.size(), kInf), std::vector<int>(clearance_.size(), -1)};
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
  out.cost[static_cast<std::size_t>(start)] = 0.0;
  open.push({0.0, start});
  while (!open.empty()) {
    const auto [cost, cell] = open.top();
    open.pop();
    if (cost > out.cost[static_cast<std::size_t>(cell)]) continue;
    for (int dy = -1; dy <= 1; ++dy)
      for (int dx = -1; dx <= 1; ++dx) {
        const int x = cell % width_ + dx, y = cell / width_ + dy;
        if ((dx == 0 && dy == 0) || x < 0 || x >= width_ || y < 0 || y >= height_) continue;
        const int next = y * width_ + x;
        const double wall = clearance_[static_cast<std::size_t>(next)];
        // 벽이나 다른 로봇에 붙어 서 있으면 멀어지는 쪽으로는 나올 수 있다
        if (wall < kSafe && wall <= clearance_[static_cast<std::size_t>(cell)]) continue;
        if (std::any_of(others.begin(), others.end(), [&](const Pose2D& other) {
              const auto far = [&](int at) { return std::hypot(center(at).x - other.x, center(at).y - other.y); };
              return far(next) < kBeside && far(next) <= far(cell);
            })) continue;
        const double to = cost + std::hypot(dx, dy) * kCell * (1.0 + 0.5 / wall);
        if (to >= out.cost[static_cast<std::size_t>(next)]) continue;
        out.cost[static_cast<std::size_t>(next)] = to, out.from[static_cast<std::size_t>(next)] = cell;
        open.push({to, next});
      }
  }
  return out;
}

}  // namespace snake_formation
