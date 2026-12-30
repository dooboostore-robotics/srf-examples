#include "engine/policy/policy_reach.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>

#include "engine/policy/lift_watch.hpp"
#include "srf_engine/math.hpp"

namespace openarm_recycling {

namespace math = srf_engine::math;
using srf_manipulation::Joints;

namespace {
constexpr double kEpisode = 8.0;  // s: 배울 때의 한 판
constexpr std::size_t kOwn = 49;  // observe() 의 수
constexpr int kActions = 8;       // 관절 일곱 · 손
}

PolicyReach::PolicyReach(ArmClient& arm, const ArmModel& model, const PickSight& sight, const std::string& onnx, double belt, double limit) : arm_(arm), model_(model), sight_(sight), mirror_(model.side() == "right"), limit_(limit), acceleration_(3.0 + 7.0 * (limit - 1.0)) {
  if (limit < 1.0 || limit > 2.0) throw std::invalid_argument("the policy learned limits of 1.0 to 2.0 rad/s, not " + std::to_string(limit));
  policy_.load(onnx);
  const auto seen = static_cast<std::int64_t>(kOwn + sight.size());
  if (policy_.inputs() != seen || policy_.outputs() != kActions) throw std::runtime_error(onnx + " takes " + std::to_string(policy_.inputs()) + " numbers and gives " + std::to_string(policy_.outputs()) + ", not " + std::to_string(seen) + " and " + std::to_string(kActions));
  const auto body = model.body();
  belt_ = mirror_.vector(math::rotate(math::conjugate(body.rotation), {belt, 0.0, 0.0})).y;
  const auto a = mirror_.joints(model.lower()), b = mirror_.joints(model.upper());
  for (std::size_t i = 0; i < a.size(); ++i) lower_.push_back(std::min(a[i], b[i])), upper_.push_back(std::max(a[i], b[i]));
}

HandView PolicyReach::view(const Joints& q) const {
  HandView hand{mirror_, model_.body(), model_.side(), {}, {}};
  const auto tip = model_.tip(q);  // 진짜 팔의 관절로
  hand.tip = hand.from_world(tip.translation);
  const srf_engine::msgs::Vector3 units[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
  for (int k = 0; k < 3; ++k) hand.axes[k] = mirror_.hand_axis(math::rotate(math::conjugate(hand.world_from_body.rotation), math::rotate(tip.rotation, units[k])), k);
  return hand;
}

std::vector<float> PolicyReach::observe(const Joints& q, const Joints& v, double finger, const HandView& hand) const {
  std::vector<float> out;  // 차례는 ml/rl_pick/env.py 의 항목들
  const auto add = [&out](const auto& values) { for (const auto value : values) out.push_back(static_cast<float>(value)); };
  add(q), add(v);
  for (std::size_t i = 0; i < q.size(); ++i) out.push_back(static_cast<float>(target_[i] - q[i]));
  add(rate_), add(std::array{finger, opening_}), add(previous_), add(std::array{hand.tip.x, hand.tip.y, hand.tip.z});
  const auto &y = hand.axes[1], &z = hand.axes[2];
  add(std::array{y.x, z.x, y.y, z.y, y.z, z.z, belt_, limit_});
  return out;
}

void PolicyReach::advance(const std::vector<float>& action, const Joints& q) {
  const auto stop = [this](double room) { return std::sqrt(2.0 * acceleration_ * std::max(room, 0.0)); };  // 이 빠르기면 한계에서 딱 선다
  for (std::size_t i = 0; i < q.size(); ++i) {
    const double want = std::min(std::max(action[i] * kSpeed * limit_, -stop(target_[i] - lower_[i])), stop(upper_[i] - target_[i]));
    rate_[i] += std::clamp(want - rate_[i], -acceleration_ * kPeriod, acceleration_ * kPeriod);
    const double ahead = std::clamp(target_[i] + rate_[i] * kPeriod, lower_[i], upper_[i]);
    target_[i] = std::clamp(ahead, q[i] - kLead, q[i] + kLead);
    previous_[i] = action[i];
  }
  previous_[7] = action[7];
}

void PolicyReach::grip(bool closed) {
  if (closed != closed_) arm_.grip(closed ? 0.0 : ArmClient::kOpen);
  closed_ = closed;
  opening_ = std::clamp(opening_ + (closed ? -1.0 : 1.0) * kFingerSpeed * kPeriod, 0.0, ArmClient::kOpen);
}

PolicyReach::End PolicyReach::run(const std::string& item, const std::stop_token& stop) {
  const double began = arm_.now();
  target_ = mirror_.joints(arm_.begin()), sent_ = target_, rate_.assign(target_.size(), 0.0), previous_.fill(0.0F);
  opening_ = ArmClient::kOpen, closed_ = false;
  LiftWatch lift;
  for (double next = began; !stop.stop_requested();) {
    const double now = arm_.now();
    if (now < next) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    next = std::max(next + kPeriod, now);
    if (now - began > kLongest) return End::Missed;
    const auto q = mirror_.joints(model_.of(arm_.pose()));
    const auto hand = view(mirror_.joints(q));
    const double finger = arm_.finger();
    auto seen = observe(q, mirror_.joints(model_.of(arm_.velocity())), finger, hand);
    const auto more = sight_.see(item, hand, kEpisode - (now - began));
    if (more.empty()) return End::Missed;
    seen.insert(seen.end(), more.begin(), more.end());
    const auto action = policy_.run(seen);
    if (!std::all_of(action.begin(), action.end(), [](float value) { return std::isfinite(value); })) throw std::runtime_error("the policy gave a number that is not finite");  // 손은 그대로 두고 이 팔은 그만둔다
    advance(action, q);
    const bool closing = action[7] <= 0.0F;
    if (closing && opening_ >= ArmClient::kOpen - 1e-6) lift.closing(hand.tip.z);  // 쥔 채 잠깐 벌리라 한 것은 새로 닫는 것이 아니다
    grip(closing);
    if (lift.lifted(now, opening_, finger, hand.tip.z)) {
      grip(true);  // 마지막 걸음이 벌리라 했어도 통까지는 쥐고 간다
      return End::Lifted;
    }
    // 제어기는 시킨 자리에서 잇고, 잰 자리에서의 빠르기도 본다: 둘 가운데 먼 쪽으로 시간을 정한다
    double seconds = kPeriod;
    for (std::size_t i = 0; i < q.size(); ++i) seconds = std::max(seconds, std::max(std::abs(target_[i] - q[i]), std::abs(target_[i] - sent_[i])) / (kGoalSpeed * limit_));
    for (std::size_t i = 0; i < q.size(); ++i) sent_[i] += (target_[i] - sent_[i]) * kPeriod / seconds;
    if (!arm_.follow(mirror_.joints(target_), seconds).empty()) return End::Stopped;
  }
  return End::Stopped;
}

}  // namespace openarm_recycling
