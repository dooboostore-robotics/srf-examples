#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "srf_simulator/robots/arm_robot.hpp"

namespace srf_default_ws::sim {

// srf_default_ws 실기 모델 = srf-simulator 가 주는 ROBOTIS TurtleBot3 Manipulation (Waffle Pi + OpenMANIPULATOR-X) + 손목 RealSense D435.
//   부품은 몸 설명 (configs/robots/default_ws_description — 제공 URDF 를 복사해 고친 것) 에 있고, 카메라 · 라이다 · 모터 보드 시뮬은
//   srf_simulator/mounts 의 장착 자리 (realsense-srf/simulator · lds03-srf/simulator · opencr-srf/simulator) 에 붙는다.
//   잡음은 장치 시뮬이 넣는다 (몸은 진실값만 — 두 번 넣지 않게)
class WafflePiArm final : public srf_simulator::robots::ArmRobot {
 public:
  // 몸 · 자리 · 물리값은 월드 파일에서 (configs/simulator/worlds/*.yaml 의 robots). noisy: 장치 시뮬에 잡음을 켰나 (noise_summary 에 적는다 — 몸 자체는 잡음 없이 물리로 돈다)
  WafflePiArm(const srf_simulator::RobotConfig& config, bool noisy, std::optional<std::uint32_t> seed)
      : ArmRobot(config, false, seed), noisy_(noisy) {}

  [[nodiscard]] std::string kind() const override { return "waffle_pi_arm"; }
  [[nodiscard]] std::string noise_summary() const { return noisy_ ? "wheel slip: physical (MuJoCo contacts)" : "off (--no-noise)"; }

  // 이 로봇의 팔 자세 (joint1 ~ 4 rad, 그리퍼 m)
  static inline const Joints kHome{0.5, -1.75, 1.35, 0.8, 0.0};
  static inline const Joints kStow{0.0, -1.75, 1.3440, 0.9023, 0.0};

 private:
  bool noisy_ = false;
};

}  // namespace srf_default_ws::sim
