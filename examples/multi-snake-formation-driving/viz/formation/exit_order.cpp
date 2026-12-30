#include "formation/exit_order.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace snake_formation {

using srf_engine::msgs::Pose2D;

namespace {
constexpr double kWide = 0.5;  // 빠져나온 자리: 벽까지 (m)
constexpr double kAway = 1.0;  // 빠져나온 자리: 줄의 로봇들에서 (m)
constexpr double kInf = std::numeric_limits<double>::infinity();
}  // namespace

std::vector<bool> ExitOrder::widest(const std::vector<Pose2D>& line) const {
  std::vector<bool> seen(static_cast<std::size_t>(space_.cells())), best(seen.size());
  std::size_t most = 0;
  for (int cell = 0; cell < space_.cells(); ++cell) {
    const auto at = space_.center(cell);
    if (seen[static_cast<std::size_t>(cell)] || space_.clearance(cell) < FreeSpace::kSafe ||
        std::any_of(line.begin(), line.end(), [&](const Pose2D& robot) { return std::hypot(robot.x - at.x, robot.y - at.y) < kAway; })) continue;
    const auto ways = space_.ways(cell, line);
    std::vector<bool> part(seen.size());
    std::size_t size = 0;
    for (std::size_t i = 0; i < part.size(); ++i)
      if (std::isfinite(ways.cost[i])) part[i] = seen[i] = true, ++size;
    if (size > most) most = size, best = std::move(part);
  }
  return best;
}

std::vector<std::size_t> ExitOrder::choose(const std::vector<Pose2D>& line) const {
  if (line.size() < 2) return {};
  const auto outside = widest(line);
  std::size_t first = 0;
  double least = kInf;
  for (std::size_t i = 1; i < line.size(); ++i) {  // 0 = 막힌 선두
    auto others = line;
    others.erase(others.begin() + static_cast<std::ptrdiff_t>(i));
    const auto ways = space_.ways(space_.cell_of(line[i].x, line[i].y), others);
    for (int cell = 0; cell < space_.cells(); ++cell) {
      const auto n = static_cast<std::size_t>(cell);
      if (!outside[n] || ways.cost[n] >= least || space_.clearance(cell) < kWide) continue;
      const auto at = space_.center(cell);
      if (std::all_of(line.begin(), line.end(), [&](const Pose2D& robot) { return std::hypot(robot.x - at.x, robot.y - at.y) >= kAway; })) least = ways.cost[n], first = i;
    }
  }
  if (first == 0) return {};
  const auto from_first = space_.ways(space_.cell_of(line[first].x, line[first].y));
  std::vector<std::size_t> order(line.size());
  std::iota(order.begin(), order.end(), std::size_t{0});
  const auto far = [&](std::size_t i) { return i == first ? -1.0 : from_first.cost[static_cast<std::size_t>(space_.cell_of(line[i].x, line[i].y))]; };
  std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return far(a) < far(b); });
  return order;
}

}  // namespace snake_formation
