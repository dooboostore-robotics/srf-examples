#pragma once
// 오른팔을 왼팔로 본다: 배운 것은 왼팔이고, 두 팔은 로봇의 가운데 면 (y = 0) 에 거울이다. 두 번 하면 처음 것
#include <utility>

#include "srf_engine/msgs.hpp"
#include "srf_manipulation/joints.hpp"

namespace openarm_recycling {

class ArmMirror {
 public:
  using Vector3 = srf_engine::msgs::Vector3;
  explicit ArmMirror(bool flips) : flips_(flips) {}  // flips: 오른팔

  [[nodiscard]] bool flips() const { return flips_; }
  [[nodiscard]] srf_manipulation::Joints joints(srf_manipulation::Joints q) const {  // 넷째 (팔꿈치) 만 두 팔이 같은 쪽으로 돈다
    if (flips_) for (std::size_t i = 0; i < q.size(); ++i) if (i != 3) q[i] = -q[i];
    return q;
  }
  [[nodiscard]] Vector3 vector(Vector3 v) const { return flips_ ? Vector3{v.x, -v.y, v.z} : v; }
  [[nodiscard]] Vector3 spin(Vector3 w) const { return flips_ ? Vector3{-w.x, w.y, -w.z} : w; }  // 도는 빠르기는 거울에서 반대로 돈다
  // 손의 축 셋 (로봇 좌표의 x · y · z): 거울 속의 손도 +y 가 제 왼 손가락이다
  [[nodiscard]] Vector3 hand_axis(Vector3 axis, int which) const {
    axis = vector(axis);
    return flips_ && which == 1 ? Vector3{-axis.x, -axis.y, -axis.z} : axis;
  }

 private:
  bool flips_;
};

}  // namespace openarm_recycling
