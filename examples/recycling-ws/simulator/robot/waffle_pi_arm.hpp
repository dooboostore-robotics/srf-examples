#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>

#include "srf_simulator/robots/arm_robot.hpp"

namespace srf_recycling_ws::sim {

// srf_recycling_ws 실기 모델 = srf-simulator 가 주는 ROBOTIS TurtleBot3 Manipulation (Waffle Pi + OpenMANIPULATOR-X) + 이 로봇의 부품:
//   손목 RealSense D435 (3D 프린트 브라켓) · 차체 앞에 뒤집어 단 Pi 카메라 · 넓힌 팔 관절 한계 · 상자 모양 LDS.
//   부품은 몸 설명 (engine/description/srf_recycling_ws_description — 제공 URDF 를 복사해 고친 것) 에 있고, 카메라 · 라이다 · 모터 보드 시뮬은
//   srf_simulator/mounts 의 장착 자리 (realsense-srf/sim · lds03-srf/sim · opencr-srf/sim) 에 붙는다.
//   잡음은 장치 시뮬이 넣는다 (몸은 진실값만 — 두 번 넣지 않게)
class WafflePiArm final : public srf_simulator::robots::ArmRobot {
 public:
  // noisy: 장치 시뮬에 잡음을 켰나 (noise_summary 에 적는다 — 몸 자체는 잡음 없이 물리로 돈다)
  WafflePiArm(bool noisy, std::optional<std::uint32_t> seed, std::string urdf_path, const std::string& srdf_path)
      : ArmRobot(turtlebot(srdf_path), std::move(urdf_path), false, seed), noisy_(noisy) {}

  [[nodiscard]] std::string kind() const override { return "waffle_pi_arm"; }
  [[nodiscard]] std::string noise_summary() const { return noisy_ ? "wheel slip: physical (MuJoCo contacts)" : "off (--no-noise)"; }

  // 이 로봇의 팔 자세 (joint1 ~ 4 rad, 그리퍼 m)
  static constexpr std::array<double, 5> kHome{0.5, -1.75, 1.35, 0.8, 0.0};
  static constexpr std::array<double, 5> kStow{0.0, -1.75, 1.3440, 0.9023, 0.0};
  static constexpr double kCameraPeriod = 1.0 / 30.0;  // 30Hz (실기 D435: color 640x360@30 · depth 640x360@30, 2026-12-10)

  // srf-simulator 가 주는 turtlebot3_manipulation 의 값 (바퀴 · 모터 · 그리퍼) 에 이 로봇의 SRDF
  static srf_simulator::RobotConfig turtlebot(const std::string& srdf_path) {
    auto config = srf_simulator::RobotConfig::load("package://srf_simulator/robots/turtlebot3_manipulation_robot.yaml", srf_simulator::with_simulator_package({}));
    config.arm->srdf = srdf_path;
    return config;
  }

 private:
  bool noisy_ = false;
};

}  // namespace srf_recycling_ws::sim
