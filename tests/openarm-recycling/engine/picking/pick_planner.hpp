#pragma once
// 벨트와 함께 가는 물건을 한 팔이 위에서 잡는 길: 어디서 만나 어느 쪽으로 닫나, 쥔 것을 어떻게 통 위로 옮기나. IK · 벨트와 난간과 통 · 두 팔의 충돌 · 빠르기가 되는 첫 자리
#include <algorithm>
#include <array>
#include <optional>
#include <string>
#include <vector>

#include "openarm_srf/arms/arm_check.hpp"
#include "engine/picking/belt_item.hpp"
#include "engine/picking/grasp_seeds.hpp"
#include "engine/picking/motion.hpp"
#include "engine/picking/pick_style.hpp"
#include "engine/planning/arm_model.hpp"

namespace openarm_recycling {

struct Belt {
  double speed = 0.0;  // m/s, +x 로
  double top = 0.0;    // m
  double rail = 0.0;   // m: 난간의 윗면
  double half = 0.0;   // m: 가운데에서 난간까지
};

struct Bin {
  std::string name;
  std::vector<std::string> kinds;  // 담을 종류
  double x = 0.0, y = 0.0, top = 0.0;
  std::array<double, 2> inside{};  // m: 안쪽의 크기 (x, y)

  [[nodiscard]] bool takes(const std::string& kind) const { return std::find(kinds.begin(), kinds.end(), kind) != kinds.end(); }
};

// 손끝과 물건이 만나는 자리. 시각은 만나는 때부터 센다
struct Meeting {
  srf_engine::msgs::Vector3 at;        // 손끝 (월드)
  srf_engine::msgs::Quaternion turn;   // 손의 방향
  srf_engine::msgs::Vector3 velocity;  // 물건과 함께 가는 빠르기
  double back = 0.0, lift = 0.0;       // m: 다가가기 전에 손의 축을 따라 물러난 거리, 들어 올린 높이
  double closing = 0.0;                // rad: 손가락이 닫히는 쪽 (월드의 각)
  std::array<double, 2> across{};      // m: 들면서 옆 (y) 으로 가도 되는 거리. 물건이 난간에 안 닿는 만큼
};

struct Pick {
  BeltItem item;
  double start = 0.0;     // s: approach 를 보낼 때 (App 의 시계)
  Motion approach;        // 물건 위로 가서 함께 간다
  double grasp_at = 0.0;  // s: grasp 를 보낼 때
  Motion grasp;           // 내려가고, 따라가며 닫고, 든다
  double close_at = 0.0;  // s: 손가락을 닫기 시작할 때
  Meeting meeting;
};

class PickPlanner {
 public:
  // map: scene 의 지도 (쥔 물건도 여기에 안 닿아야 한다), bins: 이 팔의 통들, along: 만나는 x 의 처음과 끝, now: 지금 자세. arm · check · scene 이 이것보다 오래 산다
  PickPlanner(const ArmModel& arm, const openarm_srf::ArmCheck& check, const srf_manipulation::PlanningScene& scene, srf_manipulation::PlanningScene::Map map, Belt belt, std::vector<Bin> bins, std::array<double, 2> along, const PickStyle& style, const srf_manipulation::Pose& now);

  [[nodiscard]] const srf_manipulation::Joints& wait() const { return wait_; }
  [[nodiscard]] bool takes(const std::string& kind) const;  // 이 팔이 맡은 종류
  [[nodiscard]] bool allows(const srf_manipulation::Joints& q) const { return scene_.why_invalid(q).empty(); }  // 여기 서 있어도 된다
  [[nodiscard]] srf_manipulation::Joints of(const srf_manipulation::Pose& pose) const { return arm_.of(pose); }
  [[nodiscard]] std::optional<Motion> up(const srf_manipulation::Joints& from, double by) const;  // 손의 방향 그대로 곧게 위로. 둘레는 안 본다 (제어기는 두 팔의 충돌을 본다)
  [[nodiscard]] srf_engine::msgs::Transform tip(const srf_manipulation::Joints& q) const { return arm_.tip(q); }
  // from 에 선 팔이 earliest 부터 움직여 item 을 집는 길. all_items: 손가락이 건드리면 안 되는 것들, early: 바로 떠나 위에서 기다린다, daring: 얕게 걸치거나 솟은 데를 꼬집는 것도
  [[nodiscard]] bool near(const BeltItem& item) const;  // 곧 손이 닿는 데로 온다: 이보다 멀면 pick 을 부르지 않는다
  [[nodiscard]] std::optional<Pick> pick(const BeltItem& whole, const std::vector<BeltItem>& all_items, const srf_manipulation::Joints& from, const srf_manipulation::Pose& now, double earliest, bool early, bool daring) const;
  // 물건 위에서 다시 본 자리로 내려가는 길을 고친다. 너무 옮겨 갔거나 넘어졌으면 없다
  [[nodiscard]] std::optional<Pick> again(const Pick& pick, const BeltItem& item, const srf_manipulation::Pose& now) const;
  // 떠나기 전의 pick 이 지금의 장면에서도 되나: 옮겨 간 물건 · 옆의 물건들 · 다른 팔의 자세로 처음부터 다시 본다. from 에 선 채여야 한다
  [[nodiscard]] std::optional<Pick> still(const Pick& pick, const std::vector<BeltItem>& all_items, const srf_manipulation::Joints& from, const srf_manipulation::Pose& now) const;
  // 쥔 물건을 from 에서 통 위로. 곧게 못 가면 기다리는 자세를 거쳐서
  [[nodiscard]] std::optional<Motion> deliver(const Pick& pick, const srf_manipulation::Joints& from, const srf_manipulation::Pose& now) const;
  [[nodiscard]] std::optional<Motion> go(const srf_manipulation::Joints& from, const srf_manipulation::Joints& to, const srf_manipulation::Pose& now) const;  // 곧게, 닿는 것이 없으면

 private:
  struct Grasp {
    double closing = 0.0, width = 0.0;
    std::size_t lean = 0;  // GraspSeeds::kLeans 의 번호
  };
  using Held = std::vector<srf_engine::msgs::Vector3>;  // 쥔 물건 위의 점들 (손끝 기준)
  [[nodiscard]] std::vector<Grasp> grasps(const BeltItem& item) const;
  std::vector<Grasp> aim(BeltItem& item, std::vector<BeltItem>& others) const;  // 몸통이 손보다 넓으면 item 을 그 목으로 바꾸고 몸통을 others 에 넣는다
  [[nodiscard]] bool fingers_clear(const BeltItem& item, double closing, double z, const std::vector<BeltItem>& others) const;
  [[nodiscard]] std::optional<Motion> descend(const Meeting& meeting, const srf_engine::msgs::Vector3& shift, const srf_manipulation::Joints& over, const srf_manipulation::Pose& now) const;
  [[nodiscard]] bool clear(const Motion& motion) const;
  [[nodiscard]] bool passes(const Motion& motion, double start, const std::vector<BeltItem>& items) const;  // start 에 떠난 손이 흘러가는 물건들을 안 건드린다
  [[nodiscard]] bool clear(const Motion& motion, const Held& held) const;
  [[nodiscard]] srf_manipulation::Joints find_wait(const srf_manipulation::Pose& now) const;
  [[nodiscard]] std::vector<srf_manipulation::Joints> find_drops(const Bin& bin, const srf_manipulation::Pose& now) const;

  const ArmModel& arm_;
  const openarm_srf::ArmCheck& check_;
  const srf_manipulation::PlanningScene& scene_;
  const srf_manipulation::PlanningScene::Map map_;
  const Belt belt_;
  const std::vector<Bin> bins_;
  const std::array<double, 2> along_;  // m: 이 팔은 제 쪽에서만 집는다: 두 팔이 서로의 자리에 안 든다
  const PickStyle style_;
  const srf_manipulation::Joints wait_;
  const GraspSeeds seeds_;
  std::vector<std::vector<srf_manipulation::Joints>> drops_;  // 통마다, 그 위에서 놓는 자세들
};

}  // namespace openarm_recycling
