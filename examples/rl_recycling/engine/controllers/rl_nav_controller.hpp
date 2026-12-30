#pragma once

#include <map>
#include <mutex>
#include <string>

#include "policy/nav_observation.hpp"
#include "policy/policy_folder.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_nav/controllers/controller.hpp"
#include "srf_nav/controllers/regulated_pure_pursuit_controller.hpp"

namespace rl_recycling {

// 주행 정책의 자리 (nav2 controller 플러그인). 정책은 10 Hz 로 돌고, 그 사이 틱은 앞 행동을 그대로 낸다.
// 꺼져 있거나 정책 · scan · imu · joint_states 가 없으면 RPP 로 넘기고 까닭을 diagnostics 에 낸다 (켜져 있는데 넘기면 경고도: 정책이 모는 줄 알면 안 된다).
//   파라미터 (<이름>.): enable · policy_folder · sensor_timeout · hold_current, 나머지는 RPP 것 그대로 (같은 이름 아래)
// shortcut: 목표 0.6 m 안에서 controller_server 가 속도를 줄이고 (거리 / 0.6) 마지막 제자리 회전도 서버가 한다 — 배울 때는 없던 것이다. 거기서 헤매면 배우는 쪽에 넣는다
class RlNavController final : public srf_nav::NavControllerPlugin {
 public:
  static constexpr const char* kType = "rl_recycling::RlNavController";

  ~RlNavController() override;
  void configure(srf_engine::Node& node, const std::string& name) override;
  srf_nav::Velocity compute_velocity_commands(const srf_nav::Pose2& pose, const srf_nav::Velocity& velocity, const std::vector<srf_nav::Pose2>& path,
                                              const srf_nav::Costmap& costmap, double dt) override;
  [[nodiscard]] std::string type() const override { return kType; }
  [[nodiscard]] std::string description() const override { return "주행 정책 (없으면 RPP)"; }

 private:
  void load_policy(bool enable, const std::string& folder);
  [[nodiscard]] std::string missing(const std::vector<srf_nav::Pose2>& path) const;  // 지금 정책을 못 쓰는 까닭 (mutex_ 잡고)
  void publish_diagnostics();

  srf_nav::RegulatedPurePursuitController rpp_;
  srf_engine::Parameter<bool> enable_;
  srf_engine::Parameter<std::string> policy_folder_;
  srf_engine::Parameter<double> sensor_timeout_, hold_current_;
  std::mutex mutex_;  // 아래 모두: 파라미터 콜백 · 센서 · 제어 틱 · 진단 타이머
  PolicyFolder policy_;
  std::string load_error_, reason_;  // 못 실은 까닭 · 마지막 틱에 정책을 안 쓴 까닭
  NavSensors sensors_;
  double scan_time_ = -1e9, imu_time_ = -1e9, joint_time_ = -1e9;  // 마지막으로 받은 때
  srf_nav::Velocity action_;
  double action_time_ = -1e9, tick_time_ = -1e9;
  long long steps_ = 0, handovers_ = 0, handover_events_ = 0;  // 정책이 돈 번 · 켜져 있는데 RPP 로 넘긴 틱 · 넘기기 시작한 번
  double policy_s_ = 0.0;                                      // 정책이 몬 시간
  std::map<std::string, double> handover_s_;                   // 까닭 → 켜져 있는데 RPP 가 몬 시간
  std::string last_handover_;
  double warn_time_ = -1e9;
  srf_engine::Subscription<srf_engine::msgs::LaserScan> scan_subscription_;
  srf_engine::Subscription<srf_engine::msgs::Imu> imu_subscription_;
  srf_engine::Subscription<srf_engine::msgs::JointState> joint_subscription_;
  srf_engine::Timer diagnostics_timer_;
};

}  // namespace rl_recycling
