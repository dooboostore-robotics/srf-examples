#pragma once
// 어디를 볼까: ReachMap 의 칸들
#include <array>

namespace openarm_recycling {

struct ReachOptions {
  std::array<double, 2> x{}, y{};  // 월드 (m)
  double step = 0.04;
  double z = 0.0;      // 손끝의 높이
  double above = 0.1;  // 여기까지 들어 올린 자리에도 갈 수 있어야 한다
};

}  // namespace openarm_recycling
