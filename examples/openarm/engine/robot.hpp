#pragma once
// ROS 없이 도는 OpenArm: 장치 (openarm-srf) 위의 노드 전부. 진짜 팔과 시뮬레이터가 같은 것을 돌리고 장치만 다르다.
//   팔로 가는 길은 하나다: 궤적 제어기의 목표. 받기 전에 한계 · 빠르기 · 충돌을 보고 (까닭과 함께 거절), 움직이는 내내 충돌을 다시 본다 (닿기 전에 장치가 스스로 선다: E-STOP 1)
#include <memory>
#include <vector>

#include "openarm_srf/arms/arm_check.hpp"
#include "openarm_srf/arms/arms_config.hpp"
#include "openarm_srf/hardware/openarm_base_hardware.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"

namespace openarm {

class Robot {
 public:
  enum class Start {
    ReadOnly,  // 관절을 읽기만 한다: 궤적 제어기가 없다
    Inactive,  // 읽기까지만. 힘은 사람이 켠다 (노드 openarm 의 activate)
    Active,    // 팔에 힘을 준 채
  };
  Robot(srf_engine::Context& context, openarm_srf::OpenArmBaseHardware& device, const openarm_srf::ArmsConfig& arms, const openarm_srf::ArmCheck& check, Start start);  // device · check 가 이것보다 오래 산다
  ~Robot();
  void start();  // 제어 루프. 못 하면 std::runtime_error

 private:
  srf_engine::Context& context_;
  std::vector<std::unique_ptr<srf_engine::Node>> nodes_;
};

}  // namespace openarm
