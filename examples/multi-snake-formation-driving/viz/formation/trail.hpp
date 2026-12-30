#pragma once
// 로봇 하나가 실제로 지나간 길. 뒤 로봇은 앞 로봇을 똑바로 쫓지 않고 이 길의 조금 뒤를 간다 (모퉁이를 가로지르지 않게)
#include <deque>
#include <optional>

#include "srf_engine/msgs.hpp"

namespace snake_formation {

class Trail {
 public:
  void add(const srf_engine::msgs::Pose2D& at, double gap);  // 처음에는 등 뒤로 gap 만큼 지나온 것으로 친다
  [[nodiscard]] std::optional<srf_engine::msgs::Pose2D> behind(double gap) const;  // 길을 따라 gap 만큼 뒤의 자리. 방향은 길을 따라
  [[nodiscard]] std::optional<srf_engine::msgs::Pose2D> last() const;

 private:
  std::deque<srf_engine::msgs::Pose2D> points_;
};

}  // namespace snake_formation
