#include "formation/trail.hpp"

#include <cmath>

namespace snake_formation {

using srf_engine::msgs::Pose2D;

void Trail::add(const Pose2D& at, double gap) {
  if (!points_.empty() && std::hypot(at.x - points_.back().x, at.y - points_.back().y) > 1.0) points_.clear();  // 자리를 다시 잡았다 (initialpose)
  if (points_.empty()) points_.push_back({at.x - gap * std::cos(at.theta), at.y - gap * std::sin(at.theta), at.theta});
  if (std::hypot(at.x - points_.back().x, at.y - points_.back().y) < 0.03) return;
  points_.push_back(at);
  if (points_.size() > 200) points_.pop_front();  // 3 cm 마다 하나: 6 m 넘게
}

std::optional<Pose2D> Trail::behind(double gap) const {
  double left = gap;
  for (std::size_t i = points_.size(); i-- > 1;) {
    const auto &to = points_[i], &from = points_[i - 1];
    const double step = std::hypot(to.x - from.x, to.y - from.y);
    if (step >= left) {
      const double part = left / step;
      return Pose2D{to.x + (from.x - to.x) * part, to.y + (from.y - to.y) * part, std::atan2(to.y - from.y, to.x - from.x)};
    }
    left -= step;
  }
  if (points_.empty()) return std::nullopt;
  return points_.front();
}

std::optional<Pose2D> Trail::last() const { return points_.empty() ? std::nullopt : std::optional(points_.back()); }

}  // namespace snake_formation
