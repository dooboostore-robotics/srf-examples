#pragma once
// 팔 하나의 기구학과 몸 (srf-manipulation 의 ArmChain · RobotBody), 월드에 선 자리에서
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "engine/planning/gravity_load.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_manipulation/arm_chain.hpp"
#include "srf_manipulation/planning_scene.hpp"
#include "srf_manipulation/self_collision.hpp"

namespace openarm_recycling {

class ArmModel {
 public:
  // arms: tests/openarm 의 configs/arms.yaml, side: left · right, world_from_robot: 로봇이 선 자리 (바닥)
  ArmModel(const srf_engine::Json& arms, const std::string& side, const std::map<std::string, std::string>& packages, const srf_engine::msgs::Transform& world_from_robot);

  [[nodiscard]] const std::string& side() const { return side_; }
  [[nodiscard]] const std::vector<std::string>& joints() const { return chain_.joint_names; }
  [[nodiscard]] std::string finger() const { return "openarm_" + side_ + "_finger_joint1"; }
  [[nodiscard]] srf_manipulation::Joints of(const srf_manipulation::Pose& pose) const;  // 로봇의 자세에서 이 팔의 관절만

  [[nodiscard]] srf_manipulation::Joints weight(const srf_manipulation::Joints& q) const { return gravity_->torques(chain_, q); }  // N·m: 제 무게가 관절마다 거는 힘
  [[nodiscard]] const srf_manipulation::Joints& lower() const { return chain_.lower; }  // 끝에서 비운 뒤의 한계
  [[nodiscard]] const srf_manipulation::Joints& upper() const { return chain_.upper; }
  [[nodiscard]] srf_engine::msgs::Transform body() const;  // 몸통 (openarm_body_link0) 의 월드 자리
  // 손끝 (hand_tcp) 의 월드 자리
  [[nodiscard]] srf_engine::msgs::Transform tip(const srf_manipulation::Joints& q) const;
  // seed 에서, 안 되면 정해 둔 다른 자세들에서 시작해 찾는다
  [[nodiscard]] bool solve(const srf_engine::msgs::Transform& world_tip, const srf_manipulation::Joints& seed, srf_manipulation::Joints& q) const;
  [[nodiscard]] bool follow(const srf_engine::msgs::Transform& world_tip, const srf_manipulation::Joints& seed, srf_manipulation::Joints& q) const;  // seed 에서 이어지는 해만
  // 위에서 잡는 손의 방향. closing: 손가락이 닫히는 쪽 (월드의 각, rad), tilt: 손끝이 로봇의 앞으로 (outward: 이 팔의 바깥쪽으로) 기우는 각 (0 = 똑바로 아래)
  [[nodiscard]] srf_engine::msgs::Quaternion downward(double closing, double tilt, bool outward = false) const;

  // 로봇이 now 에 서 있을 때 이 팔이 q 로 가도 되나 (지도의 물건 · 제 몸)
  [[nodiscard]] srf_manipulation::PlanningScene scene(const srf_manipulation::PlanningScene::Map& map, srf_manipulation::Pose now, const std::vector<srf_manipulation::PlanningScene::Box>& allowed = {}) const;

 private:
  static constexpr double kMargin = 0.1;  // rad: 관절의 끝까지 쓰지 않는다. 처짐을 고치느라 더 시키는 몫 (무게에 0.09 까지 쟀다)
  static constexpr double kWrist = 0.23;  // rad: 손목이 제 팔에 닿는 쪽에서는 더. 물건에 막힌 손은 시킨 자리에서 0.22 rad 까지 밀리고 (씨 41 – 52 의 길 1922 개. 열에 아홉은 0.02), 끝의 0.025 rad 앞에서 닿아 로봇이 스스로 선다
  static constexpr double kClear = 0.01;  // m: 벨트 · 난간 · 통에 두는 틈
  std::string side_;
  srf_engine::msgs::Transform world_from_robot_;
  srf_manipulation::ArmChain chain_;
  std::optional<GravityLoad> gravity_;
  std::vector<srf_manipulation::Joints> seeds_;
  std::shared_ptr<const srf_manipulation::RobotBody> body_;
};

}  // namespace openarm_recycling
