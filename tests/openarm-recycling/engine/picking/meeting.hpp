#pragma once
// 손끝과 물건이 만나는 자리. 시각은 만나는 때부터 센다
#include <array>

#include "srf_engine/msgs.hpp"

namespace openarm_recycling {

struct Meeting {
  srf_engine::msgs::Vector3 at;        // 손끝 (월드)
  srf_engine::msgs::Quaternion turn;   // 손의 방향
  srf_engine::msgs::Vector3 velocity;  // 물건과 함께 가는 빠르기
  double back = 0.0, lift = 0.0;       // m: 다가가기 전에 손의 축을 따라 물러난 거리, 들어 올린 높이
  double closing = 0.0;                // rad: 손가락이 닫히는 쪽 (월드의 각)
  std::array<double, 2> across{};      // m: 들면서 옆 (y) 으로 가도 되는 거리. 물건이 난간에 안 닿는 만큼
};

}  // namespace openarm_recycling
