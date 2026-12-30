#pragma once
// 폰을 어떻게 쥐었든 어디가 앞인지 배운다: 팔꿈치를 직각으로 가만히 있다가 (처음에는 폰을 쥘 시간을 준다), 앞을 위로 들었다가, 내려서 가만히. 위아래는 중력으로 알지만 동서남북은 폰마다 제멋대로라, 든 축에서 앞을 안다
//   들기 대신 내리면 앞뒤가 뒤집힌다: 쥔 모양을 모르니 여기서는 알 수 없다
#include <string>

#include "srf_engine/msgs.hpp"

namespace openarm {

class PhoneCalibration {
 public:
  enum class Step { STILL, RAISE, LOWER, DONE };  // 사람이 지금 할 것

  void start(double delay);  // 처음부터. delay: s, 첫 단계는 적어도 이만큼
  void restart();            // 하던 것이 틀렸다: 기다리지 않고 다시
  void take(const srf_engine::msgs::Quaternion& held, double at);  // at: 폰이 잰 때 (s)
  [[nodiscard]] bool done() const { return step_ == Step::DONE; }
  [[nodiscard]] std::string step() const;                                          // still · raise · lower · done
  [[nodiscard]] double left() const;                                               // s: 첫 단계가 끝날 수 있을 때까지
  [[nodiscard]] const srf_engine::msgs::Vector3& forward() const { return forward_; }  // 앞, 폰의 축으로: 폰이 동서남북을 새로 잡아도 그대로다

 private:
  [[nodiscard]] bool rested(const srf_engine::msgs::Quaternion& held, double at);

  Step step_ = Step::STILL;
  srf_engine::msgs::Quaternion start_, resting_;
  double resting_since_ = 0.0, highest_ = 0.0;  // s, rad
  double left_ = 0.0, at_ = 0.0;                // s: 남은 시간, 마지막으로 받은 때
  bool seen_ = false, heard_ = false;  // resting_ 이 있다. start() 뒤에 폰이 왔다
  srf_engine::msgs::Vector3 axis_, forward_{0.0, 1.0, 0.0};
};

}  // namespace openarm
