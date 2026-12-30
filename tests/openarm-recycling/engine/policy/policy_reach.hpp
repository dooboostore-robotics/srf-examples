#pragma once
// 배운 정책 (rl_pick.onnx) 이 팔 하나를 물건으로 데려가 쥐고 든다. 규칙 집기의 "위로 가서 내려가 닫고 들기" 를 대신한다
//   50 Hz 로 관측 → 정책 → 관절 목표. 목표는 규칙 집기와 같은 궤적 제어기의 액션으로만 간다: 한계 · 충돌 검사 · 스스로 서기 · E-STOP 이 그대로 듣는다
#include <array>
#include <stop_token>
#include <string>
#include <vector>

#include "engine/picking/arm_client.hpp"
#include "engine/planning/arm_model.hpp"
#include "engine/policy/pick_sight.hpp"
#include "policy/onnx_policy.hpp"

namespace openarm_recycling {

class PolicyReach {
 public:
  enum class End { Lifted, Missed, Stopped };  // 쥐고 들었다 · 시간 안에 못 들었다 · 멈추거나 끊겼다

  // belt: 벨트의 빠르기 (월드의 +x 로, m/s), limit: 제어기의 빠르기 한계 (rad/s, 1 – 2 에서 배웠다). arm · model · sight 가 이것보다 오래 산다
  PolicyReach(ArmClient& arm, const ArmModel& model, const PickSight& sight, const std::string& onnx, double belt, double limit);
  [[nodiscard]] End run(const std::string& item, const std::stop_token& stop);

 private:
  static constexpr double kPeriod = 0.02;        // s. 아래는 배운 세상과 같은 값: ml/rl_pick/env_cfg.py
  static constexpr double kLongest = 6.5;        // s (배울 때는 흔들며 버티는 1.5 s 까지 8 s)
  static constexpr double kLead = 0.3;           // rad
  static constexpr double kGoalSpeed = 0.85;     // 한계의 이만큼: 잰 자리가 그새 옮겨 간 몫을 남긴다
  static constexpr double kSpeed = 0.9;          // 한계의 이만큼: 목표가 가는 가장 큰 빠르기
  static constexpr double kFingerSpeed = 0.085;  // m/s
  static constexpr double kLift = 0.11;          // m: 닫은 자리에서 손이 이만큼 올라와
  static constexpr double kHold = 0.45;          // s: 이 동안 쥐고 있으면 든 것 (배울 때는 0.3 – 0.9)
  static constexpr double kEmpty = 0.0005;       // m: 이보다 더 닫혔으면 빈손 (ArmPicker 와 같다)

  [[nodiscard]] HandView view(const srf_manipulation::Joints& q) const;
  [[nodiscard]] std::vector<float> observe(const srf_manipulation::Joints& q, const srf_manipulation::Joints& v, double finger, const HandView& hand) const;
  void advance(const std::vector<float>& action, const srf_manipulation::Joints& q);  // 목표를 한 걸음 옮긴다
  void grip(bool closed);

  ArmClient& arm_;
  const ArmModel& model_;
  const PickSight& sight_;
  const ArmMirror mirror_;
  rl_recycling::OnnxPolicy policy_;
  double belt_;                                  // m/s: 몸 좌표의 +y 로 (거울로 본 뒤)
  const double limit_, acceleration_;            // rad/s · rad/s²
  srf_manipulation::Joints lower_, upper_;
  srf_manipulation::Joints target_, rate_;       // 거울로 본 뒤의 관절 목표와 그 빠르기
  std::array<float, 8> previous_{};              // 앞 행동 (−1 … 1)
  double opening_ = ArmClient::kOpen;            // 손가락에 시킨 자리
  bool closed_ = false;
};

}  // namespace openarm_recycling
