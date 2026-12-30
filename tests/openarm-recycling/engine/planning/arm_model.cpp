#include "engine/planning/arm_model.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <utility>

#include "engine/arm_check.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/urdf.hpp"

namespace openarm_recycling {

namespace math = srf_engine::math;
using srf_manipulation::Joints;
using srf_manipulation::PlanningScene;
using srf_manipulation::Pose;

ArmModel::ArmModel(const srf_engine::Json& arms, const std::string& side, const std::map<std::string, std::string>& packages, const srf_engine::msgs::Transform& world_from_robot) : side_(side), world_from_robot_(world_from_robot) {
  const auto robot = srf_engine::parse_urdf(openarm::text_of(arms, "urdf", packages));
  const std::string controller = side + "_joint_trajectory_controller";
  std::vector<std::string> joints;
  for (const auto& joint : arms["controllers"][controller].as_array()) joints.push_back(joint.as_string());
  std::string error;
  auto chain = srf_manipulation::ArmChain::from_urdf(robot, arms["root_frame"].as_string(), arms["tips"][controller].as_string(), joints, error);
  if (!chain) throw std::runtime_error("no chain for the " + side + " arm: " + error);
  chain_ = std::move(*chain);
  gravity_.emplace(robot, chain_);
  for (std::size_t k = 0; k < joints.size(); ++k) chain_.lower[k] += kMargin, chain_.upper[k] -= kMargin;
  auto& bent = side == "left" ? chain_.upper[5] : chain_.lower[5];  // joint6 은 한쪽 끝에서만 link5 와 link7 이 닿는다 (joint7 이 어디에 있든 0.76 부터)
  bent -= std::copysign(kWrist - kMargin, bent);
  std::mt19937 dice(1);  // 늘 같은 자세들
  for (int i = 0; i < 10; ++i) {
    Joints seed;
    for (std::size_t k = 0; k < joints.size(); ++k) seed.push_back(std::uniform_real_distribution<>(chain_.lower[k], chain_.upper[k])(dice));
    seeds_.push_back(std::move(seed));
  }
  // 제 몸은 겹치는 것만 본다: 틈까지 보는 것은 openarm::ArmCheck 다 (link5 와 link7 은 늘 4 mm 안에 붙어 있다). 다만 접은 팔꿈치의 두 링크는 그 4 mm 보다 넓게:
  //   팔은 처져서 시킨 자리에 꼭 있지 않아, 여기서 된다고 한 자세를 제어기가 거절하거나 로봇이 스스로 선다
  constexpr double kCamera = 0.03;  // m: 손목 카메라와 어깨. 물건에 걸린 손은 갈 길에서 몇 cm 벗어나고 로봇은 4 mm 에 스스로 선다. 이것이 없으면 8 mm 로 지나가는 길도 고른다
  const std::string arm = "openarm_" + side;
  body_ = std::make_shared<const srf_manipulation::RobotBody>(robot, packages, openarm::text_of(arms, "srdf", packages), joints, error, srf_manipulation::SelfPadding{.all = 0.0, .pairs = {{{arm + "_link3", arm + "_link5"}, 0.008}, {{arm + "_link1", arm + "_camera_link"}, kCamera}, {{arm + "_link2", arm + "_camera_link"}, kCamera}}});
  if (!error.empty()) throw std::runtime_error("the body of the arm is not complete: " + error);
}

Joints ArmModel::of(const Pose& pose) const {
  Joints q;
  for (const auto& joint : joints()) q.push_back(pose.at(joint));
  return q;
}

srf_engine::msgs::Transform ArmModel::body() const {
  for (const auto& [link, at] : chain_.link_transforms(chain_.lower)) if (link == "openarm_body_link0") return math::compose(world_from_robot_, at);  // 뿌리에 붙어 있다: 관절과 상관없다
  throw std::runtime_error("the arm has no openarm_body_link0");
}

srf_engine::msgs::Transform ArmModel::tip(const Joints& q) const { return math::compose(world_from_robot_, chain_.fk(q)); }

bool ArmModel::solve(const srf_engine::msgs::Transform& world_tip, const Joints& seed, Joints& q) const {
  std::string error;
  const auto target = math::compose(math::inverse(world_from_robot_), world_tip);
  return chain_.ik(target, seed, q, error, true) || std::any_of(seeds_.begin(), seeds_.end(), [&](const Joints& other) { return chain_.ik(target, other, q, error, true); });
}

bool ArmModel::follow(const srf_engine::msgs::Transform& world_tip, const Joints& seed, Joints& q) const {
  std::string error;
  return chain_.ik(math::compose(math::inverse(world_from_robot_), world_tip), seed, q, error, true);
}

srf_engine::msgs::Quaternion ArmModel::downward(double closing, double tilt, bool outward) const {
  // hand_tcp 는 +z 로 다가가고 ±y 로 닫힌다: 뒤집으면 (x 둘레 π) 아래를 보고, −y 가 closing 쪽이다
  const double facing = math::yaw_of(world_from_robot_.rotation);
  const auto down = math::multiply(math::from_yaw(closing - facing - math::kPi / 2), math::from_axis_angle({1.0, 0.0, 0.0}, math::kPi));
  const auto toward = outward ? math::from_axis_angle({1.0, 0.0, 0.0}, side_ == "left" ? tilt : -tilt) : math::from_axis_angle({0.0, 1.0, 0.0}, -tilt);
  return math::multiply(math::from_yaw(facing), math::multiply(toward, down));
}

PlanningScene ArmModel::scene(const PlanningScene::Map& map, Pose now, const std::vector<PlanningScene::Box>& allowed) const {
  return PlanningScene(body_, map, srf_manipulation::SweptCells(map.voxel_size), world_from_robot_, body_->values(now), PlanningScene::Unseen::kFree, kClear, allowed);
}

}  // namespace openarm_recycling
