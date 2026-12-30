#pragma once
// 선두가 다음에 갈 곳. 지도에서 널찍한 자리들을 미리 고르고, 섬 (미로) 둘레를 한 방향으로 가면서 앞쪽 자리 가운데 가장 오래 안 간 곳을 준다
//   앞에 갈 곳이 없으면 (길의 끝 · 막힌 곳) 방향을 바꾼다. 돌아 나올 때는 뒤따라오는 로봇들을 비켜 간다
//   들어간 길로만 나올 수 있는 자리는 줄이 돌 만큼 넓을 때만 쓴다. 못 간 자리는 1 분 동안 뺀다
#include <optional>
#include <vector>

#include "formation/free_space.hpp"
#include "srf_engine/msgs.hpp"

namespace snake_formation {

class Patrol {
 public:
  // markers: kind 가 island 인 구역 = 도는 섬 (없으면 std::runtime_error), keepout = 못 가는 곳
  Patrol(const srf_engine::msgs::OccupancyGrid& map, const srf_engine::msgs::MapMarkers& markers);

  void see(const srf_engine::msgs::OccupancyGrid& costmap, const std::vector<srf_engine::msgs::Pose2D>& robots) { space_.see(costmap, robots); }  // 지금 보이는 장애물 (의자 · 책상 · 사람): 지도에 없는 것
  void pass(const srf_engine::msgs::Pose2D& at, double now);  // 지나는 자리를 적는다
  std::optional<srf_engine::msgs::Pose2D> next(const srf_engine::msgs::Pose2D& at, double now, const std::vector<srf_engine::msgs::Pose2D>& others = {});  // 새로 고른다. others: 줄의 다른 로봇
  [[nodiscard]] std::optional<srf_engine::msgs::Pose2D> place() const;  // 마지막에 준 곳
  void restart() { direction_ = 0, given_ = nullptr; }  // 다른 로봇이 선두가 됐다: 도는 방향을 그 로봇이 보는 쪽으로 다시 정한다
  void failed(double now);  // 마지막에 준 곳에 못 갔다
  [[nodiscard]] std::vector<srf_engine::msgs::Pose2D> spots() const;

 private:
  struct Spot {
    int cell = 0;
    double seen = 0.0, closed_until = 0.0;
  };
  [[nodiscard]] double angle(int cell) const;  // 섬 가운데에서 본 방향
  [[nodiscard]] Spot* choose(const FreeSpace::Ways& out, int here, double now);  // direction_ 쪽에서
  [[nodiscard]] bool dead_end(const std::vector<Spot>& all, int cell) const;

  FreeSpace space_;
  srf_engine::msgs::Point island_;
  std::vector<Spot> spots_;
  int direction_ = 0;  // 섬 둘레를 가는 방향: 1 = 반시계, -1 = 시계. 처음 물을 때 로봇이 보는 쪽으로 정한다
  Spot* given_ = nullptr;
};

}  // namespace snake_formation
