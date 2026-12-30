#pragma once
// 로봇이 지나갈 수 있는 바닥: 지도의 벽 · 못 가는 구역 (keepout, island) · 충전소와, 지금 보이는 장애물 (의자 · 책상 · 사람)
#include <functional>
#include <optional>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace snake_formation {

class FreeSpace {
 public:
  struct Ways {
    std::vector<double> cost;  // 거리 × 좁을수록 비싸게. 못 가면 무한대
    std::vector<int> from;
  };
  struct Route {
    srf_engine::msgs::Pose2D next;               // 지금 줄 자리
    std::vector<srf_engine::msgs::Point> way;  // 로봇에서 끝까지
  };
  static constexpr double kCell = 0.1;  // 격자 (m)
  static constexpr double kSafe = 0.3;  // 로봇이 지나갈 수 있는 자리: 벽 · 장애물까지 (m)

  FreeSpace(const srf_engine::msgs::OccupancyGrid& map, const srf_engine::msgs::MapMarkers& markers);

  // costmap 의 장애물로 바꾼다. robots: 줄의 로봇들 — costmap 에 장애물로 찍힌 그 몸은 뺀다
  void see(const srf_engine::msgs::OccupancyGrid& costmap, const std::vector<srf_engine::msgs::Pose2D>& robots = {});
  [[nodiscard]] Ways ways(int start, const std::vector<srf_engine::msgs::Pose2D>& others = {}) const;  // others: 옆으로 비켜 갈 다른 로봇
  // from 에서 to 로 곧장 가도 되나. 벽이나 다른 로봇에 이미 붙어 서 있으면 더 다가가지만 않으면 된다
  [[nodiscard]] bool straight(const srf_engine::msgs::Pose2D& from, const srf_engine::msgs::Pose2D& to, const std::vector<srf_engine::msgs::Pose2D>& others) const;
  // to 의 near (m) 안까지 가는 길과, 거기서 reach (m) 안쪽의, 곧장 갈 수 있는 가장 먼 자리. 길이 없으면 nullopt
  //   로봇은 받은 목표까지 제 길로 가는데, 라이다로는 다른 로봇이 가운데의 기둥만 보인다: 곧장 갈 수 있는 자리만 주어야 옆을 스치지 않는다
  [[nodiscard]] std::optional<Route> toward(const srf_engine::msgs::Pose2D& from, const srf_engine::msgs::Pose2D& to, double reach, const std::vector<srf_engine::msgs::Pose2D>& others, double near = 0.3) const;
  [[nodiscard]] double length(const srf_engine::msgs::Pose2D& from, const srf_engine::msgs::Pose2D& to) const;  // 그 길의 길이 (m). 길이 없으면 무한대
  [[nodiscard]] int cells() const { return width_ * height_; }
  [[nodiscard]] double clearance(int cell) const { return clearance_[static_cast<std::size_t>(cell)]; }  // 가장 가까운 벽 · 장애물까지 (m)
  [[nodiscard]] srf_engine::msgs::Point center(int cell) const;
  [[nodiscard]] int cell_of(double x, double y) const;

 private:
  [[nodiscard]] std::vector<srf_engine::msgs::Point> way(const srf_engine::msgs::Pose2D& from, const srf_engine::msgs::Pose2D& to, const std::vector<srf_engine::msgs::Pose2D>& others, double near) const;  // from 에서 to 의 near 안의, 갈 수 있는 가장 가까운 곳까지. 길이 없으면 빈 것
  // 칸이 닫혔나 → 칸마다 가장 가까운 닫힌 칸까지 (m)를 이 격자로
  [[nodiscard]] std::vector<double> distances(const srf_engine::msgs::MapMetaData& grid, const std::function<bool(int x, int y)>& closed) const;

  double x0_ = 0.0, y0_ = 0.0;
  int width_ = 0, height_ = 0;
  std::vector<double> walls_, clearance_;  // 지도만 · 지금 보이는 장애물까지
};

}  // namespace snake_formation
