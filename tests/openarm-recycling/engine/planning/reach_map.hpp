#pragma once
// 벨트의 어디를 한 팔이 위에서 잡을 수 있나: 자리마다 손가락이 닫히는 쪽을 돌려 가며 IK · 벨트와 난간 · 두 팔의 충돌을 본다
#include <array>
#include <vector>

#include "openarm_srf/arms/arm_check.hpp"
#include "engine/planning/arm_model.hpp"

namespace openarm_recycling {

struct ReachOptions {
  std::array<double, 2> x{}, y{};  // 월드 (m)
  double step = 0.04;
  double z = 0.0;      // 손끝의 높이
  double above = 0.1;  // 여기까지 들어 올린 자리에도 갈 수 있어야 한다
};

class ReachMap {
 public:
  static constexpr int kClosings = 6;  // 30° 마다 (180° 를 돌면 같은 쪽이다)
  struct Cell {
    double x = 0.0, y = 0.0;
    int closings = 0;  // 잡을 수 있는 쪽의 수. 0 = 못 잡는다, kClosings = 어떻게 누워 있어도 잡는다
  };

  // now: 기다리는 자세. 거기서 곧게 갈 수 있는 것만 센다
  ReachMap(const ArmModel& arm, const openarm_srf::ArmCheck& check, const srf_manipulation::PlanningScene::Map& map, srf_manipulation::Pose now, const ReachOptions& options);
  [[nodiscard]] const std::vector<Cell>& cells() const { return cells_; }

 private:
  std::vector<Cell> cells_;
};

}  // namespace openarm_recycling
