#pragma once
// 얼마나 과감하게 뻗나. 충돌 검사 · 빠르기의 한계 · 자동 정지는 여기에 없다: 어느 쪽이든 같다
#include <stdexcept>
#include <string>

namespace openarm_recycling {

struct PickStyle {
  double middle;     // m: 로봇의 앞 가운데에서 양쪽으로 이만큼은 두 팔이 번갈아 빌려 쓴다. 0 = 저마다 제 반쪽에만
  bool keep;         // 아직 이른 길을 잡아 두었다가 떠날 때 다시 보고 간다
  bool early;        // 길이 있으면 바로 떠나 물건 위의 자리에서 기다린다. 그 손이 흘러오는 것에 걸리면 그 자리에서 기다렸다 떠난다
  bool retry;        // 놓친 것을 닿는 동안 다시 집는다
  bool crests;       // 손보다 넓은 것 (비닐 · 신문) 은 다른 일이 없을 때 위로 솟은 데를 꼬집어 본다
  double widest;     // m: 이보다 넓으면 못 쥔다. 손은 88 mm 벌어진다
  bool thin;         // 손가락 끝에만 걸리는 납작한 것도
  double fast;       // m/s: 이보다 빠르게 구르는 것은 못 따라간다
  double falling;    // m/s: 위아래로 이보다 빠르면 아직 튀거나 떨어진다

  static constexpr PickStyle careful() { return {0.0, false, false, false, false, 0.080, false, 0.15, 0.02}; }  // 제 반쪽에서, 될 것만
  static constexpr PickStyle bold() { return {0.12, true, false, false, false, 0.086, false, 0.25, 0.05}; }    // 가운데까지, 더 넓고 빠른 것도: 가장 많이 넣는다
  static constexpr PickStyle eager() { return {0.12, true, true, true, true, 0.086, true, 0.25, 0.05}; }       // 바쁘게: 많이 뻗고 많이 놓친다
  static PickStyle named(const std::string& name) {
    if (name == "careful") return careful();
    if (name == "bold") return bold();
    if (name == "eager") return eager();
    throw std::runtime_error("picking: takes careful, bold or eager, not " + name);
  }
};

}  // namespace openarm_recycling
