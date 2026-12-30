#pragma once
// 짧게 민 거리: 가만히 → 옮기고 → 가만히. 가속도를 두 번 더하면 금방 틀리지만, 멈춘 것을 알면 그때 남은 빠르기가 틀린 만큼이라 되돌려 고친다. 그래서 멈춘 뒤에야 안다
//   오래 옮기거나 (진짜 폰에서 1 초 안은 0 – 2 cm, 2 초는 10 cm 까지 틀렸다) 많이 돌린 것은 세지 않는다
#include <deque>
#include <optional>

#include "srf_engine/msgs.hpp"

namespace openarm {

class PhonePush {
 public:
  struct Moved {
    srf_engine::msgs::Vector3 way;          // m, 폰의 세상에서 (z 위)
    srf_engine::msgs::Quaternion from, to;  // 떠날 때와 멈췄을 때의 방향: 돌려서 옮겨진 몫은 쓰는 쪽이 뺀다
  };

  void clear();  // 이어지지 않는다: 다시 가만히 있을 때부터
  // held: 폰의 방향 (크기 1). at: 폰이 잰 때 (s). 방금 멈췄으면 옮겨진 것
  [[nodiscard]] std::optional<Moved> take(const srf_engine::msgs::Quaternion& held, const srf_engine::msgs::Imu& imu, double at);

 private:
  struct Sample {
    double at;
    srf_engine::msgs::Quaternion held;
    srf_engine::msgs::Vector3 pull;  // m/s², 폰의 세상에서, 중력째
    double turning;                  // rad/s
  };
  [[nodiscard]] bool still() const;            // 마지막 kRest 초 동안 가만히 있었나. 고르게 가는 것도 그렇게 보인다
  [[nodiscard]] std::optional<Moved> moved();  // samples_ 에서 옮겨진 것. 아직 가는 중이면 없다: moving_ 이 그대로다

  std::deque<Sample> samples_;      // 가만히 있는 동안은 마지막 kBefore 초, 움직이는 동안은 그때부터
  srf_engine::msgs::Vector3 rest_;  // 떠나기 전의 가속도: 중력과 치우침
  bool moving_ = false;
};

}  // namespace openarm
