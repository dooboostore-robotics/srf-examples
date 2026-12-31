#pragma once
// 한 팔이 제 통들의 종류를 벨트에서 집어 통에 넣는 일을 되풀이한다. 제 스레드에서 돈다
//   고르기 → 물건 위로 → 처짐을 다시 재고 내려가 닫기 → 쥐었나 보기 → 통 위에서 놓기. 못 쥐었으면 다음 것으로
#include <atomic>
#include <map>
#include <optional>
#include <string>
#include <thread>

#include "engine/picking/arm_client.hpp"
#include "engine/picking/doing.hpp"
#include "engine/picking/item_source.hpp"
#include "engine/picking/pick_count.hpp"
#include "engine/picking/pick_planner.hpp"
#include "engine/picking/shared_middle.hpp"
#include "engine/seeing/hand_eye.hpp"

namespace openarm_recycling {

class ArmPicker {
 public:
  // planner: 제 쪽에서만의 길, eye: 손목 카메라 (없으면 nullptr), whole: 가운데까지 가는 길 (함께 쓰지 않는 로봇이면 nullptr). 모두 이것보다 오래 산다
  ArmPicker(std::string name, ArmClient& arm, const PickPlanner& planner, ItemSource& source, HandEye* eye, SharedMiddle& middle, const PickPlanner* whole, const PickStyle& style);
  ~ArmPicker() { stop(); }
  void start();
  void stop();
  [[nodiscard]] const std::string& name() const { return name_; }
  [[nodiscard]] Doing doing() const { return doing_; }  // 도는 중에 어느 스레드에서나
  // 멈춘 뒤에
  [[nodiscard]] const std::map<std::string, PickCount>& counts() const { return counts_; }  // 종류마다
  [[nodiscard]] int refused() const { return refused_; }  // 제어기가 거절한 길
  [[nodiscard]] int stopped() const { return stopped_; }  // 멈춰서 그만뒀다 (E-STOP · 스스로 선 것 · 오류). 서 있을 때 눌린 것도다. 풀려도 다시 가지 않는다: 새로 시작하는 것은 사람이다
  [[nodiscard]] int into_middle() const { return into_middle_; }  // 가운데까지 가는 길로 집으러 간 수
  [[nodiscard]] int yielded() const { return yielded_; }  // 다른 팔의 길과 만나서 안 간 길
  [[nodiscard]] int corrected() const { return corrected_; }  // 내려가며 길을 고친 수
  [[nodiscard]] int backed_off() const { return backed_off_; }  // 손이 걸려 위로 빠진 수
  [[nodiscard]] double lag() const { return arm_.lag(); }    // s: 팔이 시킨 자리를 늦게 따라간 만큼 (잰 값)
  [[nodiscard]] double worked() const { return worked_; }    // s: 집으러 가고 나르는 데 쓴 시간
  [[nodiscard]] int kept() const { return kept_picks_; }     // 잡아 두었다가 떠난 길
  [[nodiscard]] int dropped() const { return dropped_; }     // 잡아 두었는데 떠날 때 다시 보니 안 되는 길

 private:
  void run(const std::stop_token& stop);  // work() 를 하고, 끝난 까닭을 적는다. 무엇이 던져져도 이 팔만 멈춘다
  void work(const std::stop_token& stop);
  struct Kept {  // 아직 떠날 때가 안 된 길
    Pick pick;
    const PickPlanner* planner;     // 이 길을 찾은 것
    srf_manipulation::Joints from;  // 여기 서 있어야 갈 수 있다
  };
  std::optional<Pick> depart(const std::stop_token& stop);  // 잡아 둔 길을 떠날 때가 되면 지금의 장면으로 다시 보고. 틀렸으면 버린다
  [[nodiscard]] std::vector<BeltItem> wanted(std::vector<BeltItem> items) const;  // 집어 볼 것들, 먼저 지나갈 것부터
  std::optional<Pick> choose(Doing& why, double free);  // 제 쪽에서 안 되면 가운데까지. free: 팔이 at_ 에서 떠날 수 있는 때. 아직 앞날이면 잡아만 둔다. why: 못 고른 까닭 (Keeps: 길을 잡아 두었다)
  [[nodiscard]] const PickPlanner& here() const { return whole_ ? *whole_ : planner_; }  // 어디에 서 있든 거기서 가는 길
  [[nodiscard]] ArmWay way(const std::vector<ArmWay::Leg>& legs) const;
  bool enter(const std::vector<ArmWay::Leg>& legs);  // 다른 팔의 길과 안 만나면 적는다
  bool enter(const Pick& pick);
  [[nodiscard]] std::vector<ArmWay::Leg> onward(ArmWay::Leg leg) const;  // 가던 길이 아직 안 끝났으면 그것과, 이어 갈 길
  void stand();  // at_ 에 서 있다고 적는다
  [[nodiscard]] srf_engine::msgs::Vector3 drift() const;  // m: 손이 마지막에 시킨 길에서 벗어난 만큼 (있어야 할 자리 − 있는 자리)
  [[nodiscard]] std::optional<BeltItem> see(const std::string& name, double closing) const;  // 그 물건을 지금 아는 대로. 손목 카메라가 있으면 자리는 거기서 잰 것으로
  bool correct(Pick& pick);  // 내려가는 길을 지금 본 것으로 고친다. false: 더 고칠 수 없다
  void let_go(double falls, const std::stop_token& stop);  // 손을 벌리고, 손가락이 쥐던 데서 벌어져 물건이 떨어질 때까지 (falls 초)
  void carry_out(const Pick& pick, const std::stop_token& stop);
  bool wait_until(double time, const std::stop_token& stop);  // false: 그만두라거나, 가던 길이 끊겼거나, 손이 걸렸다
  bool caught();  // 집는 길에서 손이 무엇에 걸려 못 따라온다. back_off() 할 때까지 그대로다
  void back_off(const std::stop_token& stop);  // 밀지 않고 잰 자리에서 벌리고 곧게 위로
  void refuse(const std::string& why, const std::stop_token& stop);
  bool move(const Motion& motion, const std::stop_token& stop, double when = 0.0);  // when: 떠날 때, 0 이면 지금. 거절되면 세고 1 초 쉰다

  const std::string name_;
  ArmClient& arm_;
  const PickPlanner& planner_;
  ItemSource& source_;
  HandEye* const eye_;  // 손목 카메라. 없으면 nullptr
  SharedMiddle& middle_;
  const PickPlanner* const whole_;
  const PickStyle style_;
  std::atomic<Doing> doing_ = Doing::NoItem;
  double worked_ = 0.0;          // s
  double free_at_ = 0.0;         // s: 하던 일을 마치고 at_ 에서 떠날 수 있는 때
  ArmWay::Leg going_{};          // 마지막에 시킨 길
  double arrives_ = 0.0;         // s: 그 길이 끝나는 때. 거절되어 선 뒤에는 선 때
  srf_manipulation::Joints at_;  // 처짐을 뺀, 마지막에 시킨 자리
  bool grasping_ = false;        // 마지막에 시킨 길이 집는 길이다 (내려가고, 닫고, 든다)
  bool caught_ = false;
  std::string last_;             // 마지막에 집으려던 것
  std::string landed_;           // 손가락이 위에 내려앉았던 것: 한 번만 더 집는다
  std::map<std::string, PickCount> counts_;
  int refused_ = 0, stopped_ = 0, into_middle_ = 0, yielded_ = 0, corrected_ = 0, backed_off_ = 0, kept_picks_ = 0, dropped_ = 0;
  std::optional<Kept> kept_;
  std::jthread thread_;
};

}  // namespace openarm_recycling
