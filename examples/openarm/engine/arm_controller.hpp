#pragma once
// 팔 하나 (또는 그리퍼) 의 궤적 제어기: 사람 곁에서 도는 진짜 팔이라 srf-control 의 것보다 까다롭다
//   한계 · 빠르기 · 충돌에 걸리는 목표는 까닭과 함께 거절한다. 새 목표가 앞의 것을 대신한다 (줄을 서면 늦게 움직인다). 보낸 App 이 사라지면 선다
#include <string>
#include <vector>

#include "openarm_srf/arms/arm_check.hpp"
#include "openarm_srf/openarm_base_hardware.hpp"
#include "srf_control/controllers/joint_trajectory_controller.hpp"

namespace openarm {

class ArmController final : public srf_control::JointTrajectoryController {
 public:
  ArmController(const openarm_srf::OpenArmBaseHardware& device, const openarm_srf::ArmCheck& check) : device_(device), check_(check) {}  // 둘이 이것보다 오래 산다

 protected:
  [[nodiscard]] std::string refusal(const srf_engine::msgs::control::FollowJointTrajectoryGoal& goal, const std::vector<double>& start) const override;
  [[nodiscard]] std::string stopped() const override;
  [[nodiscard]] std::vector<double> held(const std::vector<double>& measured) const override;
  [[nodiscard]] bool newest_only() const override { return true; }
  [[nodiscard]] bool needs_sender() const override { return true; }

 private:
  const openarm_srf::OpenArmBaseHardware& device_;
  const openarm_srf::ArmCheck& check_;
};

}  // namespace openarm
