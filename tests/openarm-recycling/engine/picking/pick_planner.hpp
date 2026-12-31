#pragma once
// 벨트와 함께 가는 물건을 한 팔이 위에서 잡는 길: 어디서 만나 어느 쪽으로 닫나, 쥔 것을 어떻게 통 위로 옮기나. IK · 벨트와 난간과 통 · 두 팔의 충돌 · 빠르기가 되는 첫 자리
#include <array>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "engine/picking/arm_pace.hpp"
#include "engine/picking/belt.hpp"
#include "engine/picking/belt_item.hpp"
#include "engine/picking/bin.hpp"
#include "engine/picking/grasp_seeds.hpp"
#include "engine/picking/meeting.hpp"
#include "engine/picking/motion.hpp"
#include "engine/picking/pick.hpp"
#include "engine/picking/pick_style.hpp"
#include "engine/planning/arm_model.hpp"
#include "openarm_srf/arms/arm_check.hpp"

namespace openarm_recycling {

class PickPlanner {
 public:
  // map: scene 의 지도 (쥔 물건도 여기에 안 닿아야 한다), bins: 이 팔의 통들, along: 만나는 x 의 처음과 끝, now: 지금 자세, ready: 서서 기다리는 자세 (비면 hub). arm · check · scene 이 이것보다 오래 산다
  PickPlanner(const ArmModel& arm, const openarm_srf::ArmCheck& check, const srf_manipulation::PlanningScene& scene, srf_manipulation::PlanningScene::Map map, Belt belt, std::vector<Bin> bins, std::array<double, 2> along, const PickStyle& style, const ArmPace& pace, const srf_manipulation::Pose& now, const srf_manipulation::Joints& ready);

  [[nodiscard]] const srf_manipulation::Joints& wait() const { return ready_; }
  [[nodiscard]] const Belt& belt() const { return belt_; }
  [[nodiscard]] double opens(const std::string& kind, const Motion& bring) const;  // s: bring 의 이때부터 손을 벌려도 그 종류의 통 안쪽에 떨어진다. 늦어도 다 간 때
  [[nodiscard]] bool takes(const std::string& kind) const;  // 이 팔이 맡은 종류
  [[nodiscard]] bool allows(const srf_manipulation::Joints& q) const { return scene_.why_invalid(q).empty(); }  // 여기 서 있어도 된다
  [[nodiscard]] const std::vector<std::string>& joints() const { return arm_.joints(); }
  [[nodiscard]] std::function<bool(const srf_manipulation::Pose&)> apart(const srf_manipulation::Pose& now) const;  // 관절 몇이 거기로 가도 로봇의 몸끼리 떨어져 있나, 나머지는 now 에
  [[nodiscard]] srf_engine::msgs::Transform tip(const srf_manipulation::Joints& q) const { return arm_.tip(q); }  // 손끝 (월드)
  [[nodiscard]] srf_manipulation::Joints of(const srf_manipulation::Pose& pose) const { return arm_.of(pose); }
  // from 에 선 팔이 earliest 부터 움직여 item 을 집는 길. all_items: 손가락이 건드리면 안 되는 것들, early: 바로 떠나 위에서 기다린다, daring: 얕게 걸치거나 솟은 데를 꼬집는 것도
  [[nodiscard]] bool near(const BeltItem& item) const;  // 곧 손이 닿는 데로 오고 아직 안 지나갔다: 아니면 pick 을 부르지 않는다
  [[nodiscard]] std::optional<double> narrowest(const BeltItem& item) const;  // m: 손이 닫힐 수 있는 가장 좁은 쪽의 폭. 어느 쪽으로도 손에 안 들어오면 없다
  [[nodiscard]] std::optional<Pick> pick(const BeltItem& whole, const std::vector<BeltItem>& all_items, const srf_manipulation::Joints& from, const srf_manipulation::Pose& now, double earliest, bool early, bool daring) const;
  // 물건 위에서 다시 본 자리로 내려가는 길을 고친다. 너무 옮겨 갔거나 넘어졌으면 없다
  [[nodiscard]] std::optional<Pick> again(const Pick& pick, const BeltItem& item, const srf_manipulation::Pose& now) const;
  // 내려가는 동안: 물건과 손을 다시 본 것으로 남은 길을 고친다. off: 손이 시킨 데서 벗어난 만큼 (시킨 자리 − 있는 자리), from: grasp 의 이 시간 (s) 부터 고친다. grasp 의 그 앞은 그대로다
  [[nodiscard]] std::optional<Pick> correct(const Pick& pick, const BeltItem& item, const srf_engine::msgs::Vector3& drift, double from, const srf_manipulation::Pose& now) const;
  // 떠나기 전의 pick 이 지금의 장면에서도 되나: 옮겨 간 물건 · 옆의 물건들 · 다른 팔의 자세로 처음부터 다시 본다. from 에 선 채여야 한다
  [[nodiscard]] std::optional<Pick> still(const Pick& pick, const std::vector<BeltItem>& all_items, const srf_manipulation::Joints& from, const srf_manipulation::Pose& now) const;
  // 쥔 물건을 from 에서 통 위로. 곧게 못 가면 hub 를 거쳐서
  [[nodiscard]] std::optional<Motion> deliver(const Pick& pick, const srf_manipulation::Joints& from, const srf_manipulation::Pose& now) const;
  [[nodiscard]] std::optional<Motion> up(const srf_manipulation::Joints& from, const srf_manipulation::Pose& now) const;  // 걸린 손이 곧게 위로. 벨트나 물건에 닿은 채 떠나도 된다: 로봇의 몸끼리만 본다
  [[nodiscard]] std::optional<Motion> back(const srf_manipulation::Joints& from, const srf_manipulation::Joints& ready, const srf_manipulation::Pose& now) const;  // 빈손으로 ready 로. 곧게 못 가면 hub 를 거쳐서

 private:
  [[nodiscard]] std::optional<Motion> go(const srf_manipulation::Joints& from, const srf_manipulation::Joints& to, const srf_manipulation::Pose& now, const Pace& pace) const;
  struct Grasp {
    double closing = 0.0, width = 0.0;
    std::size_t lean = 0;  // GraspSeeds::kLeans 의 번호
  };
  using Held = std::vector<srf_engine::msgs::Vector3>;  // 쥔 물건 위의 점들 (손끝 기준)
  [[nodiscard]] std::vector<Grasp> grasps(const BeltItem& item) const;
  std::vector<Grasp> aim(BeltItem& item, std::vector<BeltItem>& others) const;  // 몸통이 손보다 넓으면 item 을 그 목으로 바꾸고 몸통을 others 에 넣는다
  [[nodiscard]] bool fingers_clear(const BeltItem& item, double closing, double z, const std::vector<BeltItem>& others) const;
  [[nodiscard]] std::optional<Motion> descend(const Meeting& meeting, const srf_engine::msgs::Vector3& shift, const srf_manipulation::Joints& over, const srf_manipulation::Pose& now, int first = 0) const;  // first: 이 걸음부터, over 에서. shift: 거기서는 새 길보다 이만큼 옆에 있다
  [[nodiscard]] static srf_engine::msgs::Vector3 moved(const Pick& pick, const BeltItem& item);  // 만날 때의 물건이 생각한 데서 옮겨 간 만큼
  [[nodiscard]] bool clear(const Motion& motion) const;
  [[nodiscard]] bool passes(const Motion& motion, double start, const std::vector<BeltItem>& items) const;  // start 에 떠난 손이 흘러가는 물건들을 안 건드린다
  [[nodiscard]] bool clear(const Motion& motion, const Held& held) const;
  [[nodiscard]] srf_manipulation::Joints find_hub(const srf_manipulation::Pose& now) const;
  [[nodiscard]] std::vector<srf_manipulation::Joints> find_drops(const Bin& bin, const srf_manipulation::Pose& now) const;

  const ArmModel& arm_;
  const openarm_srf::ArmCheck& check_;
  const srf_manipulation::PlanningScene& scene_;
  const srf_manipulation::PlanningScene::Map map_;
  const Belt belt_;
  const std::vector<Bin> bins_;
  const std::array<double, 2> along_;  // m: 이 팔은 제 쪽에서만 집는다: 두 팔이 서로의 자리에 안 든다
  const PickStyle style_;
  const ArmPace pace_;
  const srf_manipulation::Joints hub_;    // 벨트 위, 제 쪽의 가운데: 집는 자리와 통으로 가는 길이 여기서 갈린다
  const srf_manipulation::Joints ready_;  // 일이 없을 때 서 있는 자세
  const GraspSeeds seeds_;
  std::vector<std::vector<srf_manipulation::Joints>> drops_;  // 통마다, 그 위에서 놓는 자세들
};

}  // namespace openarm_recycling
