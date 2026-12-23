#pragma once
// 라이다만으로 몸의 자리: 처음 (서 있을 때) 의 스캔들을 지도로 삼아 스캔마다 점–선 ICP. 실물에서도 되는 재기다 (벽이 둘 넘게 보여야 한다)
#include <optional>
#include <vector>

#include "motion.hpp"

namespace physical_ai::twin {

// 스캔이 하나씩 올 때: map = 서 있는 동안의 스캔들 (열 개쯤)
class ScanMatcher {
 public:
  struct Point {
    double x = 0.0, y = 0.0, nx = 0.0, ny = 0.0;  // 자리 · 벽의 법선
  };
  ScanMatcher(const sim::Track<srf_engine::msgs::LaserScan>& map, double lidar_x);
  std::optional<srf_engine::msgs::Pose2D> match(const srf_engine::msgs::LaserScan& scan);  // 맵을 만든 자리에서 본 base_footprint. 못 맞추면 nullopt

 private:
  double lidar_x_;
  std::vector<Point> map_;
  srf_engine::msgs::Pose2D last_;
};

// 첫 자리에서 본 base_footprint. 맞추기에 실패한 스캔은 빠진다. lidar_x = base_footprint 에서 본 라이다의 x (URDF)
sim::Track<srf_engine::msgs::Pose2D> scan_poses(const sim::Track<srf_engine::msgs::LaserScan>& scans, double lidar_x);

}  // namespace physical_ai::twin
