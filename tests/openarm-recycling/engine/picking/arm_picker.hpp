#pragma once
// 한 팔이 제 통들의 종류를 벨트에서 집어 통에 넣는 일을 되풀이한다. 제 스레드에서 돈다
//   고르기 → 물건 위로 → 처짐을 다시 재고 내려가 닫기 → 쥐었나 보기 → 통 위에서 놓기. 못 쥐었으면 다음 것으로
#include <map>
#include <optional>
#include <string>
#include <thread>

#include "engine/picking/arm_client.hpp"
#include "engine/picking/item_source.hpp"
#include "engine/picking/pick_count.hpp"
#include "engine/picking/pick_planner.hpp"
#include "engine/picking/shared_middle.hpp"
#include "engine/policy/policy_reach.hpp"

namespace openarm_recycling {

class ArmPicker {
 public:
  // reach: 배운 정책으로 집는다 (nullptr 이면 규칙으로). 고르기와 통으로 가기는 어느 쪽이든 규칙이다
  // planner: 제 자리에서의 길, whole: middle 을 빌렸을 때의 길 (빌려주지 않는 로봇이면 nullptr). 모두 이것보다 오래 산다
  ArmPicker(std::string name, ArmClient& arm, const PickPlanner& planner, ItemSource& source, SharedMiddle& middle, const PickPlanner* whole, const PickStyle& style, PolicyReach* reach = nullptr);
  ~ArmPicker() { stop(); }
  void start();
  void stop();
  [[nodiscard]] const std::string& name() const { return name_; }
  // 멈춘 뒤에
  [[nodiscard]] const std::map<std::string, PickCount>& counts() const { return counts_; }  // 종류마다
  [[nodiscard]] int refused() const { return refused_; }  // 제어기가 거절한 길
  [[nodiscard]] int skipped() const { return arm_.skipped(); }  // 제어기가 거절한 정책의 걸음
  [[nodiscard]] int stopped() const { return stopped_; }  // 멈춰서 그만뒀다 (E-STOP · 스스로 선 것 · 오류). 서 있을 때 눌린 것도다. 풀려도 다시 가지 않는다: 새로 시작하는 것은 사람이다
  [[nodiscard]] int borrowed() const { return borrowed_; }  // 가운데를 빌린 수
  [[nodiscard]] double worked() const { return worked_; }    // s: 집으러 가고 나르는 데 쓴 시간
  [[nodiscard]] int kept() const { return kept_picks_; }     // 잡아 두었다가 떠난 길
  [[nodiscard]] int dropped() const { return dropped_; }     // 잡아 두었는데 떠날 때 다시 보니 안 되는 길

 private:
  void run(const std::stop_token& stop);  // work() 를 하고, 끝난 까닭을 적는다. 무엇이 던져져도 이 팔만 멈춘다
  void work(const std::stop_token& stop);
  struct Kept {  // 아직 떠날 때가 안 된 길
    Pick pick;
    const PickPlanner* planner;     // 이것이 whole_ 이면 떠날 때 가운데를 빌린다
    srf_manipulation::Joints from;  // 여기 서 있어야 갈 수 있다
  };
  std::optional<Pick> depart(const std::stop_token& stop);  // 잡아 둔 길을 떠날 때가 되면 지금의 장면으로 다시 보고. 틀렸으면 버린다
  [[nodiscard]] std::vector<BeltItem> wanted(std::vector<BeltItem> items) const;  // 집어 볼 것들, 먼저 지나갈 것부터
  std::optional<Pick> choose();  // 제 자리에서 안 되고 가운데가 비어 있으면 빌려서
  [[nodiscard]] const PickPlanner& here() const { return middle_.held_by(this) ? *whole_ : planner_; }
  void leave_middle();  // 가운데 밖에 서 있으면 돌려준다
  void carry_out(const Pick& pick, const std::stop_token& stop);
  void rise(const std::stop_token& stop);  // 물건들 사이에 내려가 있는 손을 곧게 들어 올려, 규칙이 이어 갈 수 있는 자리로. 끝내 못 가면 던진다: 이 팔은 끝난다
  void let_go(const std::stop_token& stop);  // 손을 벌리고 물건이 빠질 때까지
  void reach_out(Pick pick, const std::stop_token& stop);  // carry_out 을 정책으로
  void bring(const Pick& pick, std::optional<Motion> way, PickCount& count, const std::stop_token& stop);  // 쥔 것을 통 위에서 놓는다. way 가 비었으면 길이 날 때까지 기다린다
  bool wait_until(double time, const std::stop_token& stop) const;  // false: 그만두라거나 가던 길이 끊겼다
  void refuse(const std::string& why, const std::stop_token& stop);
  bool move(const Motion& motion, const std::stop_token& stop);  // 거절되면 세고 1 초 쉰다

  const std::string name_;
  ArmClient& arm_;
  const PickPlanner& planner_;
  ItemSource& source_;
  SharedMiddle& middle_;
  const PickPlanner* const whole_;
  const PickStyle style_;
  PolicyReach* const reach_;
  double worked_ = 0.0;          // s
  double arrives_ = 0.0;         // s: 마지막에 시킨 길이 끝나는 때
  srf_manipulation::Joints at_;  // 처짐을 뺀, 마지막에 시킨 자리
  std::string last_;             // 마지막에 집으려던 것
  std::map<std::string, PickCount> counts_;
  int refused_ = 0, stopped_ = 0, borrowed_ = 0, kept_picks_ = 0, dropped_ = 0;
  std::optional<Kept> kept_;
  std::jthread thread_;
};

}  // namespace openarm_recycling
