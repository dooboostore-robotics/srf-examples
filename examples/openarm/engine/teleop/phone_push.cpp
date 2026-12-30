#include "engine/teleop/phone_push.hpp"

#include <algorithm>
#include <cmath>

#include "srf_engine/math.hpp"

namespace openarm {
namespace {

using srf_engine::msgs::Vector3;

constexpr double kRest = 0.16;     // s: 이만큼 가만히 있으면 멈춘 것이다
constexpr double kBefore = 0.4;    // s: 떠난 것은 조금 뒤에 안다. 이만큼 앞부터 더한다
constexpr double kGap = 0.1;       // s: 이보다 비면 그 사이를 모른다
constexpr double kLongest = 1.6;   // s: 앞뒤의 가만히 있은 것까지
constexpr double kTurning = 0.2;   // rad/s
constexpr double kTremble = 0.45;  // m/s²: 가만히 든 손 (진짜 폰에서 90 % 가 0.4 안)
constexpr double kTilt = 0.3;      // m/s²: 멈춘 뒤의 평균이 떠나기 전과 이만큼은 다르다
constexpr double kLeft = 0.3;      // 멈췄으면 남은 빠르기는 가장 빨랐던 것의 이만큼보다 작다. 크면 고르게 가는 중이다: 가속도로는 서 있는 것과 같다
constexpr double kMostTurn = 0.3;  // rad (17°)

Vector3 plus(const Vector3& a, const Vector3& b, double times) { return {a.x + times * b.x, a.y + times * b.y, a.z + times * b.z}; }
double size(const Vector3& v) { return std::hypot(v.x, v.y, v.z); }

template <class Iterator>
Vector3 mean(Iterator from, Iterator to) {
  Vector3 sum;
  for (auto one = from; one != to; ++one) sum = plus(sum, one->pull, 1.0);
  return plus({}, sum, 1.0 / static_cast<double>(std::max<std::ptrdiff_t>(1, to - from)));
}

}  // namespace

void PhonePush::clear() {
  samples_.clear();
  moving_ = false;
}

bool PhonePush::still() const {
  const auto from = std::find_if(samples_.begin(), samples_.end(), [this](const Sample& one) { return samples_.back().at - one.at <= kRest; });
  if (samples_.end() - from < 5 || samples_.back().at - from->at < 0.8 * kRest) return false;
  const auto middle = mean(from, samples_.end());
  if (moving_ && size(plus(middle, rest_, -1.0)) > kTilt) return false;
  return std::all_of(from, samples_.end(), [&middle](const Sample& one) { return one.turning < kTurning && size(plus(one.pull, middle, -1.0)) < kTremble; });
}

std::optional<PhonePush::Moved> PhonePush::moved() {
  Vector3 speed, way;
  double fastest = 0.0;
  for (std::size_t i = 1; i < samples_.size(); ++i) {
    const double passed = samples_[i].at - samples_[i - 1].at;
    const auto before = speed;
    speed = plus(speed, plus(plus(samples_[i - 1].pull, samples_[i].pull, 1.0), rest_, -2.0), 0.5 * passed);
    way = plus(way, plus(before, speed, 1.0), 0.5 * passed);
    fastest = std::max(fastest, size(speed));
  }
  if (size(speed) > kLeft * fastest) return {};
  moving_ = false;
  const auto turned = srf_engine::math::multiply(samples_.back().held, srf_engine::math::conjugate(samples_.front().held));
  if (2.0 * std::atan2(std::hypot(turned.x, turned.y, turned.z), std::abs(turned.w)) > kMostTurn) return {};
  return Moved{plus(way, speed, -0.5 * (samples_.back().at - samples_.front().at)), samples_.front().held, samples_.back().held};  // 멈췄으니 남은 빠르기는 고르게 쌓인 치우침이다
}

std::optional<PhonePush::Moved> PhonePush::take(const srf_engine::msgs::Quaternion& held, const srf_engine::msgs::Imu& imu, double at) {
  if (!samples_.empty() && at <= samples_.back().at) return {};  // 두 번 온 것 · 늦게 온 것
  if (!samples_.empty() && at - samples_.back().at > kGap) clear();
  const Sample now{at, held, srf_engine::math::rotate(held, imu.linear_acceleration), size(imu.angular_velocity)};
  if (imu.linear_acceleration_covariance[0] < 0.0 || imu.angular_velocity_covariance[0] < 0.0 || !std::isfinite(size(now.pull)) || !std::isfinite(now.turning)) {
    clear();
    return {};
  }
  samples_.push_back(now);
  if (moving_) {
    if (at - samples_.front().at > kLongest) clear();
    return moving_ && still() ? moved() : std::nullopt;
  }
  while (at - samples_.front().at > kBefore) samples_.pop_front();
  if (at - samples_.front().at < 0.8 * kBefore) return {};  // 떠나기 전을 모른다
  const auto until = std::find_if(samples_.begin(), samples_.end(), [this](const Sample& one) { return one.at - samples_.front().at > kRest; });
  const auto early = mean(samples_.begin(), until);
  if (!std::all_of(samples_.begin(), until, [&early](const Sample& one) { return one.turning < kTurning && size(plus(one.pull, early, -1.0)) < kTremble; })) return {};  // 가만히 있다가 떠난 것만
  const auto late = std::find_if(samples_.begin(), samples_.end(), [this](const Sample& one) { return samples_.back().at - one.at <= 0.5 * kRest; });
  if (size(plus(mean(late, samples_.end()), early, -1.0)) < kTilt && now.turning < kTurning) return {};
  rest_ = early, moving_ = true;
  return {};
}

}  // namespace openarm
