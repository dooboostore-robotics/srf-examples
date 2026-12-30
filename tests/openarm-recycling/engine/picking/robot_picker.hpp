#pragma once
// 로봇 한 대의 줍기: 팔마다 제 통들의 종류를 맡는다
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "engine/arm_check.hpp"
#include "engine/picking/arm_picker.hpp"
#include "engine/picking/shared_middle.hpp"
#include "engine/planning/arm_model.hpp"

namespace openarm_recycling {

class RobotPicker {
 public:
  struct Policy {  // 배운 정책으로 집을 때. 모든 팔이 같은 파일을 쓴다
    std::string onnx;
    const PickSight* sight = nullptr;
  };
  // bins: 팔 (left · right) → 그 팔의 통들, map: 둘레의 안 움직이는 것, now: 지금 자세, gains: 관절 → 모터의 게인 (N·m/rad), middle: 두 팔이 번갈아 빌려 쓰는 가운데의 반폭 (SharedMiddle). context · check · source 가 이것보다 오래 산다
  RobotPicker(srf_engine::Context& context, const srf_engine::Json& arms, const std::map<std::string, std::string>& packages, const openarm::ArmCheck& check, const srf_engine::msgs::Transform& world_from_robot,
              const srf_manipulation::PlanningScene::Map& map, const srf_manipulation::Pose& now, const Belt& belt, const std::map<std::string, std::vector<Bin>>& bins, ItemSource& source, const std::map<std::string, double>& gains, double middle, const Policy& policy);
  void start();
  void stop();
  [[nodiscard]] const ArmPicker& arm(std::size_t i) const { return sides_.at(i)->picker; }
  [[nodiscard]] std::size_t arms() const { return sides_.size(); }

 private:
  struct Room {  // 팔이 움직여도 되는 데와 거기서 찾는 길
    srf_manipulation::PlanningScene scene;
    PickPlanner planner;
    Room(const ArmModel& model, const openarm::ArmCheck& check, const srf_manipulation::PlanningScene::Map& map, const srf_manipulation::Pose& now, const Belt& belt, const std::vector<Bin>& bins, std::array<double, 2> along);
  };
  struct Side {  // 팔 하나에 딸린 것. 차례가 곧 만드는 차례다
    ArmModel model;
    Room own;                           // 가운데를 안 빌렸을 때
    std::unique_ptr<const Room> whole;  // 빌렸을 때. 빌려주지 않는 로봇에는 없다
    ArmClient client;
    std::unique_ptr<PolicyReach> reach;
    ArmPicker picker;
    Side(srf_engine::Context& context, const srf_engine::Json& arms, const std::string& side, const std::map<std::string, std::string>& packages, const openarm::ArmCheck& check, const srf_engine::msgs::Transform& world_from_robot,
         const srf_manipulation::PlanningScene::Map& map, const srf_manipulation::Pose& now, const Belt& belt, const std::vector<Bin>& bins, ItemSource& source, const std::map<std::string, double>& gains, SharedMiddle& middle, const Policy& policy);
  };
  SharedMiddle middle_;
  std::vector<std::unique_ptr<Side>> sides_;
};

}  // namespace openarm_recycling
