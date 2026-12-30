#pragma once
// 선두의 앞이 막혔을 때 줄의 새 순서: 넓은 곳으로 가장 짧게 빠져나갈 수 있는 로봇이 1번이 되고, 나머지는 그 로봇에서 가까운 차례로 선다
//   넓은 곳 = 로봇들과 지금 보이는 장애물로 갈린 바닥 가운데 가장 큰 쪽. 막힌 앞의 작은 빈터로는 나가지 않는다
#include <cstddef>
#include <vector>

#include "formation/free_space.hpp"
#include "srf_engine/msgs.hpp"

namespace snake_formation {

class ExitOrder {
 public:
  ExitOrder(const srf_engine::msgs::OccupancyGrid& map, const srf_engine::msgs::MapMarkers& markers) : space_(map, markers) {}

  void see(const srf_engine::msgs::OccupancyGrid& costmap, const std::vector<srf_engine::msgs::Pose2D>& line) { space_.see(costmap, line); }
  // line: 지금 1번부터의 자리 → 새 차례 (line 의 자리 번호). 선두 말고 나갈 수 있는 로봇이 없으면 빈 것
  [[nodiscard]] std::vector<std::size_t> choose(const std::vector<srf_engine::msgs::Pose2D>& line) const;

 private:
  [[nodiscard]] std::vector<bool> widest(const std::vector<srf_engine::msgs::Pose2D>& line) const;  // 칸마다: 가장 큰 바닥인가

  FreeSpace space_;
};

}  // namespace snake_formation
