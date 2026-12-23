#pragma once
// 동작마다의 판: 맞추기 동작 · 굽은 길은 책상 없는 방, 집기 둘은 책상 앞. 진짜 역할과 복제가 같은 판에서 시작한다
#include <string>

#include "trial.hpp"

namespace physical_ai::twin {

inline constexpr std::uint32_t kPickSeed = 1;  // 집기 동작 (사람의 손) 은 늘 같은 것

inline sim::SimulationOptions scene(const std::string& motion) {
  sim::SimulationOptions options;
  options.with_leader = false;
  options.desk = false;
  options.follower_start = {-1.0, 0.15, 0.0};
  if (motion == "pick" || motion == "approach") {
    const auto pick = sim::setup_pick(kPickSeed, motion == "pick" ? sim::Pick::Arm : sim::Pick::Look, options);
    options.desk = true;
    options.follower_start = pick.options.follower_start;
    options.object = pick.target;
  }
  return options;
}

}  // namespace physical_ai::twin
