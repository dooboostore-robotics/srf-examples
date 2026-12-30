#include "engine/planning/reach_map.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <thread>
#include <utility>

#include "srf_engine/math.hpp"

namespace openarm_recycling {

using srf_manipulation::Joints;

ReachMap::ReachMap(const ArmModel& arm, const openarm_srf::ArmCheck& check, const srf_manipulation::PlanningScene::Map& map, srf_manipulation::Pose now, const ReachOptions& options) {
  constexpr double kPi = srf_engine::math::kPi;
  now[arm.finger()] = 0.044;  // 벌린 채 간다
  const auto scene = arm.scene(map, now);
  const Joints wait = arm.of(now);
  const auto count = [&](const std::array<double, 2>& range) { return static_cast<int>(std::floor((range[1] - range[0]) / options.step + 1e-6)) + 1; };
  for (int j = 0; j < count(options.y); ++j) for (int i = 0; i < count(options.x); ++i) cells_.push_back({options.x[0] + i * options.step, options.y[0] + j * options.step, 0});

  const auto reachable = [&](const Cell& cell, double closing) {
    for (const double tilt : {0.0, 0.35, 0.7, 1.0}) {
      for (const double turn : {0.0, kPi}) {  // 손을 반 바퀴 돌려도 같은 쪽으로 닫힌다. 손목의 카메라만 반대편에 온다
        const auto rotation = arm.downward(closing + turn, tilt);
        Joints high, low;
        if (!arm.solve({{cell.x, cell.y, options.z + options.above}, rotation}, wait, high) || !arm.solve({{cell.x, cell.y, options.z}, rotation}, high, low)) continue;
        if (scene.why_invalid(high).empty() && scene.why_invalid(low).empty() && check.path(arm.joints(), {high, low}, now).empty()) return true;
      }
    }
    return false;
  };
  std::atomic<std::size_t> next{0};
  std::vector<std::jthread> workers;
  for (unsigned i = 0; i < std::min(10U, std::max(1U, std::thread::hardware_concurrency())); ++i) {
    workers.emplace_back([&] {
      for (std::size_t at = next++; at < cells_.size(); at = next++) for (int k = 0; k < kClosings; ++k) cells_[at].closings += reachable(cells_[at], k * kPi / kClosings);
    });
  }
}

}  // namespace openarm_recycling
