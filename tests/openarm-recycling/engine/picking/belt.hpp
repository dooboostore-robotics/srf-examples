#pragma once
// 물건이 흐르는 벨트

namespace openarm_recycling {

struct Belt {
  double speed = 0.0;  // m/s, +x 로
  double top = 0.0;    // m
  double rail = 0.0;   // m: 난간의 윗면
  double half = 0.0;   // m: 가운데에서 난간까지
};

}  // namespace openarm_recycling
