#include "engine/teleop/phone_calibration.hpp"

#include <algorithm>
#include <cmath>

#include "srf_engine/math.hpp"

namespace openarm {
namespace {

constexpr double kTremble = 0.06;  // rad: 가만히 든 손
constexpr double kRest = 0.4;      // s
constexpr double kRaised = 0.4;    // rad (23°): 이만큼 들어야 축을 믿는다
constexpr double kLevel = 0.5;     // 축의 위아래 몫이 이보다 크면 든 것이 아니라 옆으로 돌린 것이다

// from 에서 to 까지: 폰의 세상의 축 (z 위) × 각도 (rad), 가까운 쪽으로
struct Turned { srf_engine::msgs::Vector3 axis; double angle; };
Turned between(const srf_engine::msgs::Quaternion& from, const srf_engine::msgs::Quaternion& to) {
  const auto q = srf_engine::math::multiply(to, srf_engine::math::conjugate(from));
  const double sine = std::hypot(q.x, q.y, q.z);
  if (sine < 1e-9) return {{0.0, 0.0, 0.0}, 0.0};
  const double sign = q.w < 0.0 ? -1.0 : 1.0;
  return {{sign * q.x / sine, sign * q.y / sine, sign * q.z / sine}, 2.0 * std::atan2(sine, std::abs(q.w))};
}

}  // namespace

void PhoneCalibration::start(double delay) {
  restart();
  left_ = delay;
  heard_ = false;
}

void PhoneCalibration::restart() {
  step_ = Step::STILL;
  seen_ = false;
}

bool PhoneCalibration::rested(const srf_engine::msgs::Quaternion& held, double at) {
  if (!seen_ || between(resting_, held).angle > kTremble) resting_ = held, resting_since_ = at, seen_ = true;
  return at - resting_since_ > kRest;
}

void PhoneCalibration::take(const srf_engine::msgs::Quaternion& held, double at) {
  if (done()) return;
  if (heard_) left_ -= std::clamp(at - at_, 0.0, left_);
  at_ = at, heard_ = true;
  const bool still = rested(held, at) && left_ <= 0.0;
  if (step_ == Step::STILL || step_ == Step::RAISE) {
    if (still) start_ = held, step_ = Step::RAISE;  // 들기 전에 고쳐 쥐어도 된다
    if (step_ == Step::STILL) return;
  }
  const auto [axis, angle] = between(start_, held);
  if (step_ == Step::RAISE) {
    if (angle < kRaised) return;
    step_ = Step::LOWER, highest_ = 0.0;
  }
  if (angle > highest_) {
    highest_ = angle, axis_ = axis;
    if (std::abs(axis_.z) > kLevel) restart();
    return;
  }
  if (!still || angle > 0.5 * highest_) return;
  const double level = std::hypot(axis_.x, axis_.y);
  forward_ = srf_engine::math::rotate(srf_engine::math::conjugate(start_), {-axis_.y / level, axis_.x / level, 0.0});  // 앞을 드는 축은 오른쪽을 본다: 앞은 그 왼쪽 90°
  step_ = Step::DONE;
}

double PhoneCalibration::left() const { return left_; }

std::string PhoneCalibration::step() const {
  switch (step_) {
    case Step::STILL: return "still";
    case Step::RAISE: return "raise";
    case Step::LOWER: return "lower";
    case Step::DONE: break;
  }
  return "done";
}

}  // namespace openarm
