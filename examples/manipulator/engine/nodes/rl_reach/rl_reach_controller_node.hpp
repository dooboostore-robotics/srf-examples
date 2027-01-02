#pragma once
// 배운 정책으로 손끝을 목표로 보내는 제어기 (srf-control)
//   받는 것   target_topic (PoseStamped, base_link) — 손끝의 자리와 숙인 각 (y 축 회전). 가는 동안 계속 보낸다 (20 Hz): 0.5 초 끊기면 팔을 놓는다 (arm_servo 와 같다)
//   하는 것   25 Hz 로 정책에 묻고 (관절 속도), 100 Hz 로 관절 목표를 옮겨 command_topic (JointState) 에 낸다 → joint_state_mux. 목표가 없으면 아무것도 내지 않는다
//   막는 것   관절 한계 · 잰 각에서 max_lead 넘게 앞서는 목표 · 손끝이 min_tip_z 아래로 가는 목표
//   정책 바꾸기   파라미터 policy = 폴더. 도는 중에도 된다. 못 읽는 폴더는 거절하고 쓰던 것을 쓴다
#include <array>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "engine/policy/policy_folder.hpp"
#include "srf_control/nodes/controller_node.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_manipulation/arm_chain.hpp"

namespace manipulator {

using Joints = std::array<double, 4>;

// 손끝이 갈 곳 (base_link)
struct ReachTarget {
  srf_engine::msgs::Point position;
  double pitch = 0.0;  // rad, 아래로 숙인 각
};

// 관측 12 = joint_position 4 · tip_to_target 3 · pitch_error 1 · previous_action 4. 정의는 ml/rl_reach/env.py, 맞는지는 정책 폴더의 samples.json 으로 시험한다
[[nodiscard]] std::vector<float> reach_observation(const srf_manipulation::ArmChain& chain, const Joints& joints, const ReachTarget& target, const std::array<float, 4>& previous);

class RlReachControllerNode final : public srf_control::ControllerNode {
 public:
  explicit RlReachControllerNode(srf_engine::Context& context, srf_engine::device::Control& control, std::string name = "rl_reach_controller", std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~RlReachControllerNode() override { shutdown(); }

 private:
  void update(double time, double period) override;
  [[nodiscard]] Joints measured() const;
  void load(const std::string& folder);  // 못 읽으면 쓰던 것을 쓴다 (까닭은 로그에)

  std::vector<std::shared_ptr<srf_engine::device::StateInterface>> states_;
  srf_engine::Parameter<std::string> command_topic_;
  srf_manipulation::ArmChain chain_;
  double max_lead_ = 0.0, min_tip_z_ = 0.0;  // 켤 때 한 번 읽는다: 도는 중에 파라미터를 읽으면 정책을 싣는 동안 (파라미터 저장소가 잠긴다) 제어가 멈춘다
  srf_engine::Subscription<srf_engine::msgs::PoseStamped> subscription_;

  std::mutex mutex_;  // 아래 전부
  PolicyFolder policy_;
  std::optional<ReachTarget> goal_;
  double goal_time_ = 0.0;             // s, 마지막으로 받은 때
  Joints wanted_{};                    // 지금 내는 관절 목표
  std::array<float, 4> action_{};      // 정책의 마지막 출력 (rad/s)
  double next_ = 0.0;                  // 다음에 정책에 물을 때 (s)
};

}  // namespace manipulator
