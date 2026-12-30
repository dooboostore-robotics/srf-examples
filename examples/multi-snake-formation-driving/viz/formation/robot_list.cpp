#include "formation/robot_list.hpp"

#include <algorithm>
#include <tuple>

#include "srf_engine/math.hpp"
#include "srf_engine/net/message_origin.hpp"

namespace snake_formation {

void RobotList::hear(std::uint64_t app, const srf_engine::msgs::TFMessage& message, bool is_static, double now) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto& heard = heard_[app];
  if (!is_static) heard.at = now;  // tf_static 은 한 번 오고 만다: 살아 있다는 표시가 아니다
  for (const auto& transform : message.transforms) heard.tf->set_transform(transform, is_static);
}

std::vector<Robot> RobotList::robots(double now) {
  std::vector<Robot> out;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& [id, heard] : heard_) {
    if (now - heard.at > 3.0) continue;  // 지우지는 않는다: 다시 붙었을 때 tf_static 이 또 오지 않는다
    Robot robot{id, srf_engine::net::app_name(id), std::nullopt, false};
    if (heard.tf->can_transform("map", "base_footprint")) {
      const auto at = heard.tf->lookup_transform("map", "base_footprint").transform;
      robot.pose = srf_engine::msgs::Pose2D{at.translation.x, at.translation.y, srf_engine::math::yaw_of(at.rotation)};
    }
    out.push_back(std::move(robot));
  }
  std::sort(out.begin(), out.end(), [](const Robot& a, const Robot& b) { return std::tie(a.name, a.id) < std::tie(b.name, b.id); });
  return out;
}

}  // namespace snake_formation
