#include "formation/patrol.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "srf_map/nodes/map_marker_node.hpp"

namespace snake_formation {

namespace {
using srf_engine::msgs::Point;
using srf_engine::msgs::Pose2D;

constexpr double kWide = 0.5;       // 널찍한 자리: 벽까지 (m)
constexpr double kTurn = 0.7;       // 막다른 곳이라도 줄이 돌아 나올 수 있는 자리: 벽까지 (m)
constexpr double kApart = 1.1;      // 자리끼리 (m)
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kDegree = 3.14159265358979323846 / 180.0;

double wrap(double a) { return std::remainder(a, 360.0 * kDegree); }
double between(const Point& a, const Point& b) { return std::hypot(a.x - b.x, a.y - b.y); }
}  // namespace

Patrol::Patrol(const srf_engine::msgs::OccupancyGrid& map, const srf_engine::msgs::MapMarkers& markers) : space_(map, markers) {
  const auto island = std::find_if(markers.zones.begin(), markers.zones.end(), [](const auto& zone) { return zone.kind == "island"; });
  if (island == markers.zones.end()) throw std::runtime_error("no zone of the kind island in markers.yaml");
  const auto corners = srf_map::zone_footprint(*island);
  for (const auto& corner : corners) island_.x += corner.x / static_cast<double>(corners.size()), island_.y += corner.y / static_cast<double>(corners.size());

  std::vector<int> cells(static_cast<std::size_t>(space_.cells()));
  std::iota(cells.begin(), cells.end(), 0);
  std::stable_sort(cells.begin(), cells.end(), [this](int a, int b) { return space_.clearance(a) > space_.clearance(b); });
  std::vector<Spot> all;
  for (const int cell : cells) {
    if (space_.clearance(cell) < kWide) break;
    if (std::all_of(all.begin(), all.end(), [&](const Spot& other) { return between(space_.center(cell), space_.center(other.cell)) > kApart; })) all.push_back({cell});
  }
  for (const Spot& spot : all)
    if (space_.clearance(spot.cell) >= kTurn || !dead_end(all, spot.cell)) spots_.push_back(spot);
}

double Patrol::angle(int cell) const {
  const Point p = space_.center(cell);
  return std::atan2(p.y - island_.y, p.x - island_.x);
}

// 양옆 (섬을 도는 두 방향) 의 자리로 가는 두 길이 이 자리에서 0.7 m 넘게 떨어져서도 겹치면, 들어간 길로 나와야 하는 곳이다
bool Patrol::dead_end(const std::vector<Spot>& all, int cell) const {
  const FreeSpace::Ways out = space_.ways(cell);
  const auto road = [&](double side) {
    const Spot* best = nullptr;
    double least = kInf;
    for (const Spot& other : all) {
      const auto i = static_cast<std::size_t>(other.cell);
      if (other.cell == cell || !std::isfinite(out.cost[i])) continue;
      const double score = 3.0 * std::abs(wrap(angle(other.cell) - angle(cell) - side)) + 3.0 * std::max(0.0, 0.8 - space_.clearance(other.cell)) + 0.3 * between(space_.center(other.cell), island_);
      if (score < least) least = score, best = &other;
    }
    std::vector<Point> points;
    for (int at = best == nullptr ? -1 : best->cell; at >= 0; at = out.from[static_cast<std::size_t>(at)])
      if (between(space_.center(at), space_.center(cell)) > 0.7) points.push_back(space_.center(at));
    return points;
  };
  const auto one = road(-45.0 * kDegree), other = road(45.0 * kDegree);
  if (one.empty() || other.empty()) return true;
  return std::any_of(one.begin(), one.end(), [&](const Point& a) { return std::any_of(other.begin(), other.end(), [&](const Point& b) { return between(a, b) < 0.35; }); });
}

void Patrol::pass(const Pose2D& at, double now) {
  for (auto& spot : spots_)
    if (between(space_.center(spot.cell), {at.x, at.y, 0.0}) < 0.75) spot.seen = now;
}

Patrol::Spot* Patrol::choose(const FreeSpace::Ways& out, int here, double now) {
  Spot* best = nullptr;
  double most = -kInf;
  for (auto& spot : spots_) {
    const double ahead = wrap(angle(spot.cell) - angle(here)) * direction_ / kDegree, cost = out.cost[static_cast<std::size_t>(spot.cell)];
    if (ahead < 15.0 || ahead > 60.0 || cost < 0.6 || cost > 12.0 || now < spot.closed_until) continue;
    const double score = now - spot.seen - 1.2 * ahead;
    if (score > most) most = score, best = &spot;
  }
  return best;
}

std::optional<Pose2D> Patrol::next(const Pose2D& at, double now, const std::vector<Pose2D>& others) {
  if (direction_ == 0) direction_ = (at.x - island_.x) * std::sin(at.theta) - (at.y - island_.y) * std::cos(at.theta) >= 0.0 ? 1 : -1;
  const int here = space_.cell_of(at.x, at.y);
  const FreeSpace::Ways out = space_.ways(here, others);
  given_ = choose(out, here, now);
  if (given_ == nullptr) {  // 길의 끝이다: 돌아 나갈 곳이 있을 때만 방향을 바꾼다
    direction_ = -direction_;
    given_ = choose(out, here, now);
    if (given_ == nullptr) direction_ = -direction_;
  }
  return place();
}

std::optional<Pose2D> Patrol::place() const {
  if (given_ == nullptr) return std::nullopt;
  const Point to = space_.center(given_->cell);
  return Pose2D{to.x, to.y, wrap(angle(given_->cell) + direction_ * 90.0 * kDegree)};
}

void Patrol::failed(double now) {
  if (given_ != nullptr) given_->closed_until = now + 60.0;
}

std::vector<Pose2D> Patrol::spots() const {
  std::vector<Pose2D> out;
  for (const auto& spot : spots_) out.push_back({space_.center(spot.cell).x, space_.center(spot.cell).y, 0.0});
  return out;
}

}  // namespace snake_formation
