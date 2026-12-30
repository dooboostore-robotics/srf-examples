#pragma once
// 정책이 보는 손의 자리: 로봇 몸 (openarm_body_link0) 의 좌표, 거울로 본 뒤
#include <array>
#include <string>

#include "engine/policy/arm_mirror.hpp"
#include "srf_engine/msgs.hpp"

namespace openarm_recycling {

struct HandView {
  ArmMirror mirror{false};
  srf_engine::msgs::Transform world_from_body;
  std::string side;                                // left · right
  srf_engine::msgs::Vector3 tip;
  std::array<srf_engine::msgs::Vector3, 3> axes;  // 손의 x · y · z

  [[nodiscard]] srf_engine::msgs::Vector3 in_hand(const srf_engine::msgs::Vector3& v) const;   // 몸 좌표의 화살표를 손의 축으로
  [[nodiscard]] srf_engine::msgs::Vector3 from_world(const srf_engine::msgs::Vector3& p) const;  // 점
  [[nodiscard]] srf_engine::msgs::Vector3 turn_from_world(const srf_engine::msgs::Vector3& v) const;  // 화살표
};

}  // namespace openarm_recycling
