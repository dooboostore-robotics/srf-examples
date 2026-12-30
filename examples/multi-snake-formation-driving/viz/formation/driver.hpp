#pragma once
// 로봇 한 대를 달리게 하는 것. 모두 바로 돌아온다: 답이 늦은 로봇 하나가 다른 로봇을 늦추지 않게
#include "srf_engine/msgs.hpp"

namespace snake_formation {

class Driver {
 public:
  enum class State { Idle, Driving, Arrived, Failed };

  virtual ~Driver() = default;
  virtual void drive(const srf_engine::msgs::Pose2D& to) = 0;  // 지도 위의 자리. 앞의 목표는 버린다
  virtual void back_up(double distance) = 0;                   // 바라보는 쪽 그대로 뒤로 (m)
  virtual void turn(double angle) = 0;                         // 제자리에서 왼쪽으로 (rad, 음수 = 오른쪽)
  virtual void halt() = 0;                                     // 그 로봇의 모든 주행 목표를 취소한다 (남이 보낸 것까지)
  virtual void limit_speed(double percent) = 0;                // 가장 빠른 속도의 몇 %. 0 = 제한 없음
  [[nodiscard]] virtual State state() const = 0;
};

}  // namespace snake_formation
