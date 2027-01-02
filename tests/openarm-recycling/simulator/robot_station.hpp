#pragma once
// 로봇 한 대의 자리: 그 로봇의 App 과 물리 속의 두 팔 위에, examples/openarm 의 노드들 (제어기 · 충돌 검사 · E-STOP) 을 그대로 돌린다
#include <memory>
#include <string>

#include "engine/robot.hpp"
#include "openarm_srf/arms/arms_config.hpp"
#include "openarm_srf/simulator/hardware/simulated_openarm_hardware.hpp"
#include "srf_engine/app.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/simulator.hpp"

namespace openarm_recycling {

class RobotStation {
 public:
  // body: 월드에 이미 선 로봇. check · simulator 가 이것보다 오래 산다
  RobotStation(srf_simulator::Simulator& simulator, srf_simulator::robots::ArmRobot& body, const openarm_srf::ArmsConfig& arms, const openarm_srf::ArmCheck& check, srf_engine::Context::Options options);

  [[nodiscard]] const srf_simulator::robots::ArmRobot& body() const { return body_; }
  [[nodiscard]] srf_simulator::render::Pose base() const { return srf_simulator::render::Pose::rpy({body_.pose.x, body_.pose.y, body_.z}, {0.0, 0.0, body_.pose.theta}); }  // 선 자리. z: 받침과 단이 URDF 보다 높인 만큼
  [[nodiscard]] srf_engine::Context& context() { return app_.context(); }
  [[nodiscard]] const openarm_srf::OpenArmBaseHardware& device() const { return device_; }

 private:
  srf_simulator::robots::ArmRobot& body_;
  srf_engine::App app_;
  openarm_srf::simulator::SimulatedOpenArmHardware device_;
  std::unique_ptr<openarm::Robot> robot_;
};

}  // namespace openarm_recycling
