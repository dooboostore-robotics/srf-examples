#pragma once

#include <array>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/node.hpp"
#include "srf_manipulation/arm_chain.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_simulator/robots/arm_collision.hpp"

namespace rl_recycling {

// 집기 정책의 자리: move_action 을 받아 그대로 base_action 으로 넘기되, enable 이면 집기의 "내리기" goal 하나만 스스로 한다 (arm_servo/joint_target).
//   내리기 = 바로 앞에 성공한 goal 이 "집게를 grip_open 으로 열고 위에" 이고, 이번이 같은 x · y 에서 pre_grasp_m 아래 · 집게 유지 (grip < 0).
//   미션은 실패하면 같은 자리를 다른 손목 각으로 다시 보낸다 — 앞의 "위" 를 기억해 그것도 받는다 (attempts 는 집기마다 한 번, intercepted 는 goal 마다).
//   움직이기 전에 길 전체를 본다: 관절 한도 · 손끝 높이 (min_tcp_z) · 자기 충돌 · 손가락 아닌 것과 바닥. 도는 중에는 joint_states 가 낡거나 trajectory_execution_event "stop" (팔 멈추기 · E-STOP) 이 오면 멈춘다.
// shortcut: 지금은 정책 대신 곧은 내리기 (손끝 직선) — 정책은 2단계 (examples/rl_recycling/ml/rl_pick) 에서 descend() 의 목표만 바꾼다
class RlPickNode final : public srf_engine::Node {
 public:
  using Goal = srf_manipulation::MoveGroupGoal;
  using Feedback = srf_manipulation::MoveGroupFeedback;
  using Result = srf_manipulation::MoveGroupResult;
  using Joints = std::array<double, 4>;

  RlPickNode(srf_engine::Context& context, std::string name, std::map<std::string, srf_engine::ParamValue> parameters, const std::string& urdf_path,
             const std::string& srdf_path);
  ~RlPickNode() override;

  // 그 자세로 가면 안 되는 까닭 (비었으면 괜찮다)
  [[nodiscard]] std::string blocked(const Joints& joints) const;

 private:
  using Handle = srf_engine::ServerGoalHandle<Goal, Feedback>;

  [[nodiscard]] Result execute(Handle& handle);
  [[nodiscard]] Result forward(Handle& handle);
  [[nodiscard]] Result descend(Handle& handle);
  [[nodiscard]] bool is_descend(const Goal& goal) const;
  void sleep(double seconds) const;  // 로봇 시간 (시뮬 시각)
  void publish_diagnostics();

  srf_engine::Parameter<bool> enable_;
  srf_engine::Parameter<double> rate_;
  srf_engine::Parameter<double> descend_speed_;
  srf_engine::Parameter<double> max_time_;
  srf_engine::Parameter<double> joint_state_timeout_;
  srf_engine::Parameter<double> release_time_;
  srf_engine::Parameter<double> grip_open_;
  srf_engine::Parameter<double> pre_grasp_m_;
  srf_engine::Parameter<double> min_tcp_z_;
  srf_engine::Parameter<std::string> base_action_;
  std::optional<srf_manipulation::ArmChain> chain_;
  srf_simulator::robots::ArmCollision collision_;

  mutable std::mutex mutex_;  // measured_ · measured_at_ · last_
  std::optional<Joints> measured_;
  double measured_at_ = 0.0;
  std::string last_;  // 마지막으로 가로챈 것의 끝

  std::optional<srf_engine::msgs::Point> above_;  // 마지막으로 성공한 "위에서 열기" (실행 스레드만 만진다)
  bool counted_ = false;
  std::atomic<bool> busy_{false};
  std::atomic<bool> stopping_{false};
  std::atomic<int> attempts_{0}, intercepted_{0}, failed_{0}, stale_{0};
  std::unique_ptr<srf_engine::ActionClient<Goal, Feedback, Result>> base_;
  std::unique_ptr<srf_engine::ActionServer<Goal, Feedback, Result>> action_;
};

}  // namespace rl_recycling
