#include "engine/walk/gait.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace chameleon {

namespace {
// The foot that steps after FL, FR, RL, RR. The same round for each way, turned with it: the body leans from side to side only once, and no foot gets so far under the plate that its fingers hit it
constexpr std::array<int, 4> kForward{3, 2, 0, 1}, kBack{2, 3, 1, 0}, kLeft{3, 0, 1, 2}, kRight{1, 2, 3, 0};
constexpr int kSettle = 4;
constexpr double kTurnSpeed = 0.15;    // rad/s, of toward: a few degrees a step
constexpr double kLight = 0.05;         // after two feet at a time, before one: what the two that come down carry. With 0 the other two would be all, and two points do not hold up a body: 0 / 0
constexpr double kSpeedUp = 1.5, kSlowDown = 0.5;  // s, to the top speed and back: gently away, but it stops within 3 cm. Measured: sped up in 0.5 s it is pushed half as hard again
constexpr double kHomeError = 0.003;  // m: a foot this near its place needs no step
double smooth(double t) { return t * t * (3.0 - 2.0 * t); }
double toward(double from, double to, double most) { return from + std::clamp(to - from, -most, most); }
}  // namespace

Gait::Spot Gait::home(std::size_t leg, const Place& from, const GaitOptions& options) const {
  const auto at = legs_[leg].at(options.radius, 0.0, toward_);
  return {from.x + std::cos(from.yaw) * at[0] - std::sin(from.yaw) * at[1], from.y + std::sin(from.yaw) * at[0] + std::cos(from.yaw) * at[1]};
}

Place Gait::ahead(double seconds) const {
  const double yaw = middle_.yaw + speed_.yaw * seconds / 2.0;  // the way is an arc: its chord
  return {middle_.x + (std::cos(yaw) * speed_.x - std::sin(yaw) * speed_.y) * seconds, middle_.y + (std::sin(yaw) * speed_.x + std::cos(yaw) * speed_.y) * seconds,
          middle_.yaw + speed_.yaw * seconds};
}

void Gait::stand(const GaitOptions& options) {
  middle_ = place(), lean_ = lean_from_ = lean_to_ = {}, speed_ = moving_ = {};
  leg_ = -1, phase_ = lifted_ = 0.0, toward_ = options.toward, turned_ = true;
  for (std::size_t i = 0; i < 4; ++i) feet_[i] = home(i, middle_, options);
}

void Gait::next_leg(const GaitOptions& options) {
  const bool stopping = speed_.x == 0.0 && speed_.y == 0.0 && speed_.yaw == 0.0;
  for (std::size_t i = 0; i < 4; ++i) gave_[i] = !steps(i) ? 1.0 : pairs_ && !options.pairs ? kLight : 0.0;
  lean_from_ = lean_, phase_ = 0.0, leant_ = 0.0, step_ = options, pairs_ = options.pairs;
  leg_ = kSettle, lean_to_ = {};
  const auto& after = std::abs(speed_.y) > std::abs(speed_.x) ? (speed_.y > 0.0 ? kLeft : kRight) : speed_.x < 0.0 ? kBack : kForward;
  const auto away_from_home = [&](int leg) {
    const auto at = home(static_cast<std::size_t>(leg), middle_, options);
    const auto& foot = feet_[static_cast<std::size_t>(leg)];
    return std::hypot(at[0] - foot[0], at[1] - foot[1]) >= kHomeError;
  };
  for (int i = 0; i < 4; ++i) {
    const int leg = stepped_ = pairs_ ? (stepped_ + 1) % 2 : after[static_cast<std::size_t>(stepped_)];
    if (stopping && !away_from_home(leg) && !(pairs_ && away_from_home(3 - leg))) continue;
    leg_ = leg;
    break;
  }
  if (leg_ == kSettle) return;
  Spot all{}, others{};
  for (std::size_t i = 0; i < 4; ++i)
    for (std::size_t k = 0; k < 2; ++k) all[k] += feet_[i][k] / 4.0, others[k] += steps(i) ? 0.0 : feet_[i][k] / (pairs_ ? 2.0 : 3.0);
  const auto then = ahead((1.0 - options.swing / 2.0) * options.step_time);  // the middle of the swing
  if (pairs_) {  // over the line between the two feet on the floor
    lean_to_ = {others[0] - then.x - options.ahead * std::cos(then.yaw), others[1] - then.y - options.ahead * std::sin(then.yaw)};
    return;
  }
  const double away = std::hypot(others[0] - all[0], others[1] - all[1]);
  lean_to_ = {all[0] + (others[0] - all[0]) / away * options.lean - then.x, all[1] + (others[1] - all[1]) / away * options.lean - then.y};
}

void Gait::advance(double dt, const Velocity& wanted, const GaitOptions& asked) {
  const GaitOptions options = leg_ < 0 ? asked : step_;
  toward_ = toward(toward_, asked.toward, kTurnSpeed * dt), turned_ = toward_ == asked.toward;
  const auto at_home = legs_[0].at(options.radius, 0.0);  // also when it is narrow: turning faster, the weight would come to the edge
  const double arm = std::hypot(at_home[0], at_home[1]), top = top_speed(options);
  const double fast = std::hypot(wanted.x, wanted.y) + std::abs(wanted.yaw) * arm, scale = fast > top ? top / fast : 1.0;
  // Here and not in a velocity smoother before it: that one's slow beginning would look like a slow command, walked one foot at a time, and it jolts when it changes to two
  const auto ramp = [&](double from, double to, double most) { return toward(from, to, most * dt / (from * to >= 0.0 && std::abs(to) > std::abs(from) ? kSpeedUp : kSlowDown)); };
  speed_ = {ramp(speed_.x, wanted.x * scale, top), ramp(speed_.y, wanted.y * scale, top), ramp(speed_.yaw, wanted.yaw * scale, top / arm)};
  const auto before = place();
  if (leg_ < 0) {
    next_leg(asked);
    if (leg_ == kSettle) {  // nobody wants to walk, and every foot is at its place
      leg_ = -1, moving_ = {};
      return;
    }
  }
  middle_ = ahead(dt);
  const double last = phase_;
  phase_ = std::min(1.0, phase_ + dt / options.step_time);
  const double leaning = 1.0 - options.swing;  // until this phase
  leant_ = smooth(std::min(1.0, phase_ / leaning));
  for (std::size_t k = 0; k < 2; ++k) lean_[k] = lean_from_[k] + (lean_to_[k] - lean_from_[k]) * leant_;
  if (leg_ != kSettle && phase_ > leaning) {
    if (last <= leaning) swing_from_ = feet_;
    const double swing = (phase_ - leaning) / options.swing, left = (1.0 - phase_) * options.step_time;
    const auto then = ahead(left + ((pairs_ ? 1.0 : 2.0) - options.swing / 2.0) * options.step_time);  // then it stands until its next turn: at its place in the middle of that time
    for (std::size_t i = 0; i < 4; ++i) {
      if (!steps(i)) continue;
      auto to = home(i, then, options);
      to[0] += std::cos(then.yaw) * catch_[0] - std::sin(then.yaw) * catch_[1], to[1] += std::sin(then.yaw) * catch_[0] + std::cos(then.yaw) * catch_[1];
      for (std::size_t k = 0; k < 2; ++k) feet_[i][k] = swing_from_[i][k] + (to[k] - swing_from_[i][k]) * smooth(swing);
    }
    lifted_ = options.lift * std::sin(std::numbers::pi * swing);
  }
  if (phase_ >= 1.0) {
    lifted_ = 0.0;
    const bool still_fast = pairs_ && !asked.pairs && std::hypot(speed_.x, speed_.y) + std::abs(speed_.yaw) * arm > top_speed(asked) + 1e-6;  // first slower, then one foot at a time: the feet that wait would stay behind and come under the plate
    if (leg_ == kSettle) leg_ = -1, lean_ = {};
    else next_leg(still_fast ? options : asked);
  }
  const auto now = place();
  const double c = std::cos(now.yaw), s = std::sin(now.yaw), x = (now.x - before.x) / dt, y = (now.y - before.y) / dt;
  moving_ = {c * x + s * y, -s * x + c * y, (now.yaw - before.yaw) / dt};
}

Place Gait::place() const { return {middle_.x + lean_[0], middle_.y + lean_[1], middle_.yaw}; }

// The weight is over the middle of the body: its shares f hold it up (sum f = 1) without turning it over (sum f x = sum f y = 0). With four feet there are many such shares: the most even one.
// "give" takes a foot out of it little by little while the body leans away from it, and brings it back after the step
std::array<double, 4> Gait::loads() const {
  std::array<double, 4> give{1.0, 1.0, 1.0, 1.0};
  double sum = 0.0;
  for (std::size_t i = 0; i < 4; ++i) give[i] = leg_ < 0 ? 1.0 : gave_[i] + ((steps(i) ? 0.0 : 1.0) - gave_[i]) * leant_, sum += give[i];
  if (pairs_ && leg_ >= 0) {  // two feet: half and half
    for (double& share : give) share /= sum;
    return give;
  }
  return share(feet(0.0), give);
}

std::array<double, 4> Gait::share(const std::array<Point, 4>& at, const std::array<double, 4>& give) {
  double s = 0.0, x = 0.0, y = 0.0, xx = 0.0, xy = 0.0, yy = 0.0;
  for (std::size_t i = 0; i < 4; ++i) {
    const double g = give[i], px = at[i][0], py = at[i][1];
    s += g, x += g * px, y += g * py, xx += g * px * px, xy += g * px * py, yy += g * py * py;
  }
  const double a = xx * yy - xy * xy, b = xy * y - x * yy, c = x * xy - xx * y, whole = s * a + x * b + y * c;  // Cramer
  std::array<double, 4> out{};
  for (std::size_t i = 0; i < 4; ++i) out[i] = std::max(0.0, give[i] * (a + b * at[i][0] + c * at[i][1]) / whole);
  return out;
}

std::array<Point, 4> Gait::feet(double height) const {
  const auto body = place();
  const double c = std::cos(body.yaw), s = std::sin(body.yaw);
  std::array<Point, 4> out{};
  for (std::size_t i = 0; i < 4; ++i) {
    const double x = feet_[i][0] - body.x, y = feet_[i][1] - body.y;
    out[i] = {c * x + s * y, -s * x + c * y, -height + (steps(i) ? lifted_ : 0.0)};
  }
  return out;
}

}  // namespace chameleon
