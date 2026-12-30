#pragma once
// 팔 하나와 그 그리퍼에게 시킨다: examples/openarm 의 궤적 제어기의 액션으로만 (한계 · 빠르기 · 충돌은 거기서 본다), 상태는 그 토픽으로
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "engine/picking/motion.hpp"
#include "openarm_srf/arms/arm_goals.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_engine/topic/subscription.hpp"

namespace openarm_recycling {

class ArmClient {
 public:
  static constexpr double kOpen = 0.044;    // m: 손가락 하나가 다 벌린 자리
  static constexpr double kEmpty = 0.0005;  // m: 이보다 더 닫혔으면 쥔 것이 없다. 빈손은 0.0001 안, 찌그러진 병의 접힌 데는 0.0014 부터 (시뮬레이터에서 잰 값)

  using Sag = std::function<srf_manipulation::Joints(const srf_manipulation::Joints&)>;
  // side: left · right, sag: 그 자세에서 무게에 처지는 만큼 (rad). 비면 잰 것만 쓴다
  ArmClient(srf_engine::Context& context, const std::string& side, std::vector<std::string> joints, Sag sag = {});

  [[nodiscard]] double now() const { return context_.now(); }
  [[nodiscard]] bool ready() const;                          // 두 제어기와 모든 관절의 소식이 왔다
  [[nodiscard]] std::map<std::string, double> pose() const;  // 로봇의 모든 관절 (잰 것)
  [[nodiscard]] std::map<std::string, double> velocity() const;  // rad/s (잰 것)
  [[nodiscard]] bool still() const;                                 // 이 팔이 서 있다 (잰 빠르기)
  srf_manipulation::Joints begin();                          // 제어기가 지금 시키는 자리: 여기서부터 이 클라이언트가 시킨다. 처짐은 여기서 0 부터 더해 간다
  [[nodiscard]] double finger() const;                       // m: 손가락이 있는 자리 (잰 것)

  // 처짐 = 시킨 자리 − 잰 자리. 길마다 자세에서 센 처짐을 미리 더 시키고, 여기서 잰 그 나머지 (쥔 물건 · 늦음) 를 뒤에 보내는 길이 더한다
  void measure_sag();
  // 빈 글, 또는 가지 않은 까닭: 제어기가 거절했거나, 로봇이 섰다 (stopped)
  std::string move(const Motion& motion);
  // 로봇이 선 까닭 (E-STOP · 스스로 선 것 · 힘이 빠진 것), 또는 늦게 온 거절
  [[nodiscard]] const std::string& trouble();
  // 로봇이 섰다. 가는 길이 없을 때 눌렸다 풀린 E-STOP 도 안다. 풀려도 그대로다: 이 클라이언트는 다시 시키지 않고, 사람이 새로 시작하면 새 클라이언트가 한다
  [[nodiscard]] bool stopped() { return !trouble().empty() && !refused_late_; }
  void halt() { arm_.cancel(); }  // 가던 길을 세운다
  // trouble() 이 멈춤이 아니라 늦게 온 거절이다: 그 길은 가지 않았다
  [[nodiscard]] bool refused_late() const { return refused_late_; }
  // 까닭을 잊고 다시 계획할 자리: 제어기가 지금 시키는 자리에서 처짐의 몫을 뺀 곳. 무엇 때문에 끊겼든 팔은 거기서 잇는다
  srf_manipulation::Joints resume();
  void skip_refused();  // 따라가는 걸음 (follow) 이 늦게 거절됐다: 그 걸음만 안 갔으니 세고 잊는다. 선 까닭은 안 지운다
  [[nodiscard]] int skipped() const { return skipped_; }
  std::string grip(double opening);
  // 있는 자리에서 q 까지 seconds 동안 곧게. 잇달아 부르면 새것이 앞의 것을 대신한다 (정책의 걸음). 처짐은 더하지 않는다.
  //   빈 글, 또는 팔이 선 까닭. 거절된 걸음은 안 간 것뿐이라 말하지 않는다: 다음 걸음이 새로 묻는다
  std::string follow(const srf_manipulation::Joints& q, double seconds);

 private:
  using State = srf_engine::msgs::control::JointTrajectoryControllerState;

  srf_engine::Context& context_;
  const std::vector<std::string> joints_;
  const std::string finger_;
  openarm_srf::ArmGoals arm_, gripper_;
  int skipped_ = 0;         // 거절된 걸음
  double gripped_ = kOpen;  // m: 마지막으로 시킨 손가락
  std::string trouble_;
  bool refused_late_ = false;  // trouble_ 이 거절이다
  mutable std::mutex mutex_;
  bool pressed_ = false;               // 이 클라이언트가 생긴 뒤로 E-STOP 이 걸린 적이 있다
  std::optional<std::string> press_;   // 마지막으로 들은 누름의 이름. 누를 때마다 새것이고 풀려도 남는다
  std::map<std::string, double> pose_, velocity_;
  State state_;
  const Sag weight_;
  srf_manipulation::Joints sag_, sent_sag_, last_sag_;  // 잰 나머지 · 마지막에 보낸 점에 든 나머지 · 그 앞의 길의 것
  srf_engine::Subscription<srf_engine::msgs::JointState> joint_states_;  // 마지막에: 콜백이 위의 것을 만진다
  srf_engine::Subscription<State> arm_state_;
  srf_engine::Subscription<srf_engine::msgs::Bool> e_stop_;
  srf_engine::Subscription<srf_engine::msgs::String> e_stop_press_;
};

}  // namespace openarm_recycling
