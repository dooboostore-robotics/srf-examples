#pragma once

namespace openarm_recycling {

// 손만 보고 물건을 들었는지 안다: 닫은 자리에서 손이 올라왔고, 그동안 손가락이 시킨 만큼 못 닫히고 있다 (사이에 무엇이 있다).
class LiftWatch {
 public:
  static constexpr double kLift = 0.11;      // m: 닫은 자리에서 손이 이만큼 올라와
  static constexpr double kHold = 0.45;      // s: 이 동안 쥐고 있으면 든 것 (배울 때는 0.3 – 0.9)
  static constexpr double kEmpty = 0.0005;   // m: 이보다 더 닫혔으면 빈손 (ArmPicker 와 같다)
  static constexpr double kSqueeze = 0.002;  // m: 시킨 것보다 이만큼 덜 닫혀야 무엇을 누르고 있는 것

  void closing(double height) { closed_at_ = height; }  // 벌린 손이 닫기 시작했다
  // told: 손가락에 시킨 자리 · finger: 잰 자리 · height: 손끝의 높이
  [[nodiscard]] bool lifted(double now, double told, double finger, double height) {
    const bool up = finger > kEmpty && finger - told > kSqueeze && height > closed_at_ + kLift;
    if (!up) since_ = -1.0;
    else if (since_ < 0.0) since_ = now;
    return up && now - since_ >= kHold;
  }

 private:
  double closed_at_ = 1e9, since_ = -1.0;  // 닫은 적이 없으면 든 것도 없다
};

}  // namespace openarm_recycling
