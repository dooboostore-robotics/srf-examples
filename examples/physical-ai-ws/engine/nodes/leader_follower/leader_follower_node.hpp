#pragma once
// 리더 → 팔로워: 사람이 손으로 움직이는 리더를 이 로봇 (팔로워) 이 따라 한다. 팔과 바퀴를 따로 켠다 (둘 다 처음에는 꺼짐).
//
//   리더 App (leader 링크) : joint_states · arm/torque_state · wheel/torque_state
//   팔   : 리더 관절 → 한계 · 속도 제한 → arm_joint_command (arm_command_controller)
//   바퀴 : 리더 바퀴 속도 → 몸의 v · w → 작은 값은 0 → 속도 · 가속 한계 → cmd_vel_leader (twist_mux). 바퀴 각도는 맞추지 않는다
//   서비스 leader_follower/enable_arm · leader_follower/enable_base (std_srvs/SetBool) — 거절하면 까닭을 돌려준다
//   leader_follower/state (String JSON, latched) · leader/joint_states (받은 그대로 — 녹화 · viz)
//
//   팔 상태  off → align (천천히 리더 자세로) → follow (1:1)
//            리더 값이 끊기거나 리더 토크가 off 가 아니면 hold (마지막 명령 유지) → 돌아오면 align 부터
//            끄면 내기만 멈춘다 — 토크는 건드리지 않아 팔이 그 자리를 지킨다
//   바퀴     같은 일이 생기면 바로 0 을 내고 꺼진다. 돌아와도 다시 켜야 간다
//
// 두 로봇의 토픽 이름이 같아서 App 끼리 바로 이으면 cmd_vel · arm_joint_command · tf 가 섞인다. 그래서 리더 값은 따로 만든 Context (leader) 로만 받는다.
#include <array>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"

namespace physical_ai {

class LeaderFollowerNode final : public srf_engine::Node {
 public:
  LeaderFollowerNode(srf_engine::Context& context, srf_engine::Context& leader, std::string name = "leader_follower",
                     std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~LeaderFollowerNode() override;

 private:
  static constexpr std::size_t kJoints = 5;  // joint1 ~ 4, 그리퍼
  using Joints = std::array<double, kJoints>;
  enum class Arm { Off, Align, Follow, Hold };

  struct Heard {  // 마지막으로 들은 글과 그때
    std::string text;
    double time = -1e18;
  };

  void on_leader_joint_states(const srf_engine::msgs::JointState& message);
  srf_engine::msgs::SetBoolResponse enable_arm(bool on);
  srf_engine::msgs::SetBoolResponse enable_base(bool on);
  // 따라갈 수 없는 까닭 ("" = 없다). torque = 리더의 그 토크 상태, what = "팔" · "바퀴"
  [[nodiscard]] std::string trouble(const Heard& torque, const char* what) const;
  void tick();
  void tick_arm(double dt);
  void tick_base(double dt);
  void stop_base(const std::string& reason);
  void publish_state();

  srf_engine::Parameter<std::vector<std::string>> joints_;
  srf_engine::Parameter<std::vector<double>> lower_limits_, upper_limits_;
  srf_engine::Parameter<double> align_speed_, align_gripper_speed_, align_tolerance_;
  srf_engine::Parameter<double> max_joint_speed_, max_gripper_speed_;
  srf_engine::Parameter<double> gripper_closing_;  // 리더 그리퍼가 이보다 닫히면 끝까지 닫힌 쪽으로 더 조인다
  srf_engine::Parameter<double> wheel_radius_, wheel_separation_;
  srf_engine::Parameter<double> max_linear_speed_, max_angular_speed_, max_linear_accel_, max_angular_accel_;
  srf_engine::Parameter<double> linear_deadband_, angular_deadband_;
  srf_engine::Parameter<double> leader_timeout_;

  std::mutex mutex_;  // 아래 전부: 리더 링크의 콜백은 이 노드의 줄 (strand) 밖에서 온다
  Joints leader_{};
  double leader_linear_ = 0.0, leader_angular_ = 0.0;
  double leader_time_ = -1e18;
  Heard leader_arm_torque_, leader_wheel_torque_, own_arm_torque_, own_wheel_torque_;
  std::optional<Joints> measured_;  // 이 로봇의 잰 관절

  Arm arm_ = Arm::Off;
  Joints command_{};
  std::optional<double> gripper_command_;  // 마지막으로 낸 그리퍼 명령: 물건을 쥔 그리퍼는 덜 닫힌 채로 재여, 잰 값에서 다시 시작하면 놓친다
  bool base_on_ = false;
  double linear_ = 0.0, angular_ = 0.0;
  std::string arm_reason_, base_reason_, last_state_;
  double last_tick_ = -1.0;

  std::vector<srf_engine::Subscription<srf_engine::msgs::String>> leader_strings_;
  srf_engine::Subscription<srf_engine::msgs::JointState> leader_joints_;
};

}  // namespace physical_ai
