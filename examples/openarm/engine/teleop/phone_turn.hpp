#pragma once
// 폰이 기준에서 얼마나 돌았나, IMU 의 방향만으로. 옮겨진 것은 IMU 로 알 수 없다: 가속도를 두 번 더하면 진짜 폰에서 11 초에 14 m, 밀리는 것을 걸러도 2 분에 2 m 가 틀렸다. 짧게 민 것만은 안다 (PhonePush). 동서남북은 폰마다 제멋대로라 기준에서 돈 만큼만 쓴다
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "engine/teleop/phone_calibration.hpp"
#include "engine/teleop/phone_push.hpp"
#include "srf_engine/msgs.hpp"

namespace openarm {

class PhoneTurn {
 public:
  void take(const srf_engine::msgs::Imu& imu, double now);  // now: 받은 때 (s)
  void forget(double delay);                                            // 기준이 없다: 어디가 앞인지부터 다시 배운다 (PhoneCalibration::start)
  void resume();                                            // 폰이 왔다, 또는 돌아왔다: 여기서부터 다시 센다. 앞은 그대로 두지만, 기준이 없거나 방향이 이어지지 않으면 (폰이 새로 잡았다) 앞도 새로 정한다
  // 폰이 없는 까닭, 또는 빈 글. timeout: 이만큼 (s) 안 오면 끊긴 것
  [[nodiscard]] std::string missing(double now, double timeout) const;
  [[nodiscard]] bool calibrated() const;
  [[nodiscard]] std::string calibration() const;  // 사람이 지금 할 것: PhoneCalibration::step()
  [[nodiscard]] double calibration_left() const;    // s
  [[nodiscard]] bool jumped() const;   // 방향이 튀었다: resume() 까지 turn() 을 믿지 않는다
  [[nodiscard]] bool too_far() const;  // 기준에서 너무 돌렸다
  // 기준에서 돈 것, 로봇의 축으로 (x 앞, y 왼쪽, z 위): 기준일 때 PhoneCalibration 이 배운 쪽이 앞이다
  [[nodiscard]] srf_engine::msgs::Quaternion turn() const;
  [[nodiscard]] double angle() const;  // rad: 그 크기
  // m: 지난번에 물은 뒤로 앞 (+) · 뒤 (-) 로 짧게 민 거리. reach: 팔꿈치에서 폰까지, 돌려서 옮겨진 몫을 뺀다
  [[nodiscard]] double take_push(double reach);

 private:
  void latch();  // 지금의 방향을 기준으로, 배운 앞을 앞으로. mutex_ 를 쥐고 부른다

  mutable std::mutex mutex_;
  std::optional<srf_engine::msgs::Quaternion> now_, start_;
  PhoneCalibration calibration_;
  PhonePush push_;
  std::vector<PhonePush::Moved> pushed_;  // take_push() 를 기다린다
  double ahead_ = 0.0;  // rad: 폰의 세상에서 로봇의 앞
  double at_ = -std::numeric_limits<double>::infinity();
  bool jumped_ = false;
};

}  // namespace openarm
