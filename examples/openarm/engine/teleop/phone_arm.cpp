#include "engine/teleop/phone_arm.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "srf_engine/math.hpp"

namespace openarm {
namespace {

constexpr double kShortest = 0.15;  // s: 걸음의 길이. 걸음 사이 (0.05 s) 보다 길어 팔이 사이에 서지 않고, 폰의 떨림이 여기서 눌린다
constexpr double kMargin = 0.1;     // rad: 한계에서 이만큼 안쪽까지만. 처진 팔이 넘어가지 않고, 손목 (joint6) 은 끝에서 제 몸에 닿는다
constexpr double kFarthest = 2.6;  // rad: 손은 이보다 더 안 돈다. 180° 를 넘으면 반대쪽으로 돌아간다
constexpr double kBack = 0.25;     // s: 거절되면 이만큼 앞서 있던 자리로
constexpr double kMoved = 0.01;    // rad
constexpr double kSag = 0.15;      // rad: 팔이 무게로 시킨 자리보다 처지는 만큼 (openarm-srf 와 같다)
constexpr double kHome = 0.6;      // 걸음마다 켠 때의 자세로 당기는 몫. IK 가 손의 자리를 다시 맞추므로 남는 관절 (팔꿈치) 만 따른다. 0.3 까지는 차렷에서 들었다 내릴 때 팔꿈치가 다른 쪽으로 와서 몸에 막혔다 (12 cm)
constexpr double kStanding = 0.01;  // rad/s: 관절이 모두 이보다 느리면 팔이 선 것이다
constexpr double kStuck = 0.15;     // s: 목표가 남았는데 이만큼 서 있으면 더 못 가는 것이다
constexpr double kStep = 1e-4;     // rad: 이보다 작으면 간 것이 아니다
constexpr double kThere = 0.002;    // m: 다 왔다
constexpr double kOff = 0.01;       // m: IK 의 답이 목표에서 이보다 멀면 팔이 거기 못 닿는다
constexpr double kPushed = 0.04;     // m: 이보다 짧은 것은 민 것이 아니라 손이 떨린 것이다
constexpr double kPushMost = 0.4;   // m: 사람은 1 초에 이보다 멀리 못 민다. 잘못 안 것이다
constexpr double kSilentArm = 1.0;  // s: 제어기가 답하지 않는 것을 이만큼은 기다린다
constexpr double kTurnWeight = 0.08;  // m/rad: 위치가 먼저다. 방향을 먼저 맞추면 손목이 금방 한계에 닿아 팔이 선다

// m
double apart(const srf_engine::msgs::Transform& a, const srf_engine::msgs::Transform& b) { return std::hypot(a.translation.x - b.translation.x, a.translation.y - b.translation.y, a.translation.z - b.translation.z); }

std::string name_of(const srf_engine::Json& own, const std::string& phone) {
  if (!own["controller"].is_string()) throw std::runtime_error("teleop." + phone + ": controller is missing");
  return own["controller"].as_string();
}

}  // namespace

PhoneArm::PhoneArm(srf_engine::Context& context, std::string phone, const srf_engine::Json& own, const openarm_srf::ArmsConfig& arms, const srf_engine::UrdfRobot& robot, const std::vector<openarm_srf::Joint>& limits)
    : phone_(std::move(phone)), goals_(context, name_of(own, phone_), arms.controller(name_of(own, phone_)).joints) {
  const auto& joints = goals_.joints();
  for (const auto& joint : joints) {
    const auto limit = std::find_if(limits.begin(), limits.end(), [&joint](const openarm_srf::Joint& one) { return one.name == joint; });
    if (limit == limits.end()) throw std::runtime_error("teleop." + phone_ + ": " + joint + " is not a joint of the arms");
    limits_.push_back(*limit);
  }
  const auto& tip = arms.controller(name_of(own, phone_)).tip;
  std::string error = "it has no tip in the arms config";
  auto chain = !tip.empty() ? srf_manipulation::ArmChain::from_urdf(robot, arms.root_frame(), tip, joints, error) : std::nullopt;
  if (!chain) throw std::runtime_error("teleop." + phone_ + ": " + error);
  chain_ = std::move(*chain);
}

std::string PhoneArm::start(const Positions& measured, double now, double delay) {
  if (!goals_.has_arm()) return say("no arm that takes commands is connected");
  sent_.clear(), before_.clear();
  for (std::size_t i = 0; i < limits_.size(); ++i) {
    const auto at = measured.find(limits_[i].name);
    if (at == measured.end() || !std::isfinite(at->second)) return say("it is not known where " + limits_[i].name + " is");
    before_.push_back(at->second), sent_.push_back({at->second, 0.0});
    chain_.lower[i] = std::min(limits_[i].lower + kMargin, at->second);  // 켤 때 한계 밖에 있던 관절은 더 나가지만 않는다
    chain_.upper[i] = std::max(limits_[i].upper - kMargin, at->second);
  }
  home_ = {before_.begin(), before_.end()};
  turn_.forget(delay);  // 폰이 오면 step() 이 그때의 폰과 팔을 기준으로 잡는다
  absent_ = standing_ = true;
  sent_at_ = moving_at_ = now;
  target_ = home_;
  blocked_.clear(), unreachable_.clear();
  slow_ = false;
  trail_.clear();
  goals_.forget();
  return {};
}

srf_engine::msgs::Quaternion PhoneArm::turned(double sensitivity) const {
  const auto q = turn_.turn();
  const double sine = std::hypot(q.x, q.y, q.z);
  if (sine < 1e-9) return {0.0, 0.0, 0.0, 1.0};
  const double sign = q.w < 0.0 ? -1.0 : 1.0;  // 가까운 쪽으로
  return srf_engine::math::from_axis_angle({sign * q.x / sine, sign * q.y / sine, sign * q.z / sine}, std::min(2.0 * std::atan2(sine, std::abs(q.w)) * sensitivity, kFarthest));
}

std::string PhoneArm::step(const Positions& measured, double now, double timeout, const Following& how, openarm_srf::ArmWalk& way) {
  if (const auto why = goals_.refused(); !why.empty()) {  // 팔은 몇 ms 뒤의 자리로 다시 보므로, 여기서 된다고 본 걸음도 거절할 때가 있다. 막힌 것과 같다: 거기 선다
    // 그 자리에 버티면 두 팔이 번갈아 거절되며 서로 파고든다: 방금 지나온 자리로 물러난다. 거기 서 있었으면 팔이 있는 데로 반씩: 몸 가까이에서 처진 팔은 서 있으라는 것도 거절돼 갇힌다
    const bool back = !trail_.empty() && !std::equal(before_.begin(), before_.end(), trail_.front().second.begin(), [](double a, double b) { return std::abs(a - b) < kMoved; });
    for (std::size_t i = 0; i < sent_.size(); ++i) {
      const double at = measured.at(limits_[i].name);
      before_[i] = back ? trail_.front().second[i] : at + 0.5 * std::clamp(before_[i] - at, -kSag, kSag);
      sent_[i] = {before_[i], 0.0};
    }
    trail_.clear();
    way.restart(goals_.joints(), before_);
  }
  if (const auto why = goals_.trouble(); !why.empty()) return say(why);
  if (goals_.full() && now - sent_at_ < kSilentArm) return {};
  srf_manipulation::Joints here;
  for (const auto& joint : sent_) here.push_back(joint.position);
  absent_ = !turn_.missing(now, timeout).empty();
  const bool missing = absent_ || !turn_.calibrated();
  if (!missing && (standing_ || turn_.jumped() || turn_.too_far())) {
    begin_ = goal_ = chain_.fk(here);
    turn_.resume();
  }
  standing_ = missing;
  if (missing) {
    goal_ = chain_.fk(here);
  } else {
    if (const double pushed = turn_.take_push(how.reach); std::abs(pushed) > kPushed && std::abs(pushed) < kPushMost) begin_.translation.x += how.push * pushed;  // 한 번에 옮겨도 팔은 제 빠르기로 간다
    const auto turn = turned(how.sensitivity);
    const auto arm = srf_engine::math::rotate(turn, {how.reach, 0.0, 0.0});  // 팔꿈치에서 손까지
    auto& from = begin_.translation;
    goal_ = {{from.x - how.reach + arm.x, from.y + arm.y, from.z + arm.z}, srf_engine::math::multiply(turn, begin_.rotation)};
    const auto hand = chain_.fk(here);
    if (apart(goal_, hand) < kThere || std::any_of(sent_.begin(), sent_.end(), [](const auto& joint) { return std::abs(joint.velocity) > kStanding; })) moving_at_ = now;
    if (now - moving_at_ > kStuck) {
      unreachable_ = blocked_.empty() ? "out of reach" : blocked_, edge_ = hand;
      from = {from.x + hand.translation.x - goal_.translation.x, from.y + hand.translation.y - goal_.translation.y, from.z + hand.translation.z - goal_.translation.z};  // 돈 각도는 그대로 센다: 손이 목표에 가 있었으면 달라지는 것이 없어, 폰을 되돌리면 제자리로 온다
      begin_.rotation = srf_engine::math::multiply(srf_engine::math::conjugate(turn), hand.rotation);
      goal_ = hand;
      moving_at_ = now;  // 다음에 붙일 때까지 틈을 둔다: 걸음마다 붙이면 떠나려는 것까지 지운다
    }
  }
  auto seed = here;
  for (std::size_t i = 0; i < seed.size(); ++i) seed[i] += kHome * (home_[i] - seed[i]);
  const auto wanted = missing ? here : chain_.nearest(goal_, seed, kTurnWeight);  // 팔이 간 데서부터: 막힌 동안 답이 팔을 두고 멀리 가면 폰이 돌아와도 팔은 못 돌아온다
  target_ = wanted;
  const auto part_way = [&](double part) {
    auto at = here;
    for (std::size_t i = 0; i < at.size(); ++i) at[i] += part * (wanted[i] - here[i]);
    return at;
  };
  if (missing) {
    unreachable_.clear();
  } else {
    const auto why = way.at(goals_.joints(), wanted);
    if (!why.empty() || apart(goal_, chain_.fk(wanted)) > kOff) {  // 목표도 팔이 갈 수 있는 끝에 선다: 폰을 되돌리면 거기서 바로 돌아온다
      unreachable_ = why.empty() ? "out of reach" : why;
      double most = why.empty() ? 1.0 : 0.0;
      if (!why.empty())
        for (double step = 0.5; step > 0.02; step /= 2.0)
          if (way.at(goals_.joints(), part_way(most + step)).empty()) most += step;
      target_ = part_way(most);
      edge_ = chain_.fk(target_);
      auto& from = begin_.translation;
      from = {from.x + edge_.translation.x - goal_.translation.x, from.y + edge_.translation.y - goal_.translation.y, from.z + edge_.translation.z - goal_.translation.z};
      begin_.rotation = srf_engine::math::multiply(srf_engine::math::conjugate(turned(how.sensitivity)), edge_.rotation);
      goal_ = edge_;
    } else if (!unreachable_.empty() && apart(goal_, edge_) > kOff) {
      unreachable_.clear();
    }
  }
  const double passed = std::clamp(now - sent_at_, 0.0, kShortest);
  sent_at_ = now;
  auto speed = how.max_speed;
  bool near = false;
  for (const double part : {0.5, 1.0}) {
    auto to = here, on = here;  // 가려는 쪽과, 지금 가고 있는 쪽: 폰이 방향을 바꿔도 팔은 잠깐 가던 데로 간다
    for (std::size_t i = 0; i < here.size(); ++i) {
      const double v = std::min(std::abs(sent_[i].velocity) + how.max_acceleration * kShortest, how.max_speed), far = v * how.look_ahead + v * v / (2.0 * how.max_acceleration);
      to[i] += part * std::clamp(wanted[i] - here[i], -far, far);
      on[i] += part * std::copysign(std::abs(sent_[i].velocity) * how.look_ahead + sent_[i].velocity * sent_[i].velocity / (2.0 * how.max_acceleration), sent_[i].velocity);
    }
    for (const auto* pose : {&to, &on}) {
      if (!way.at(goals_.joints(), *pose).empty() || !way.meets(goals_.joints(), *pose).empty()) near = true, speed = std::min(speed, how.near_speed);
    }
    if (part == 1.0) way.coming(goals_.joints(), on);
  }
  slow_ = near && std::any_of(sent_.begin(), sent_.end(), [](const auto& joint) { return std::abs(joint.velocity) > kStanding; });
  auto next = sent_;
  std::vector<double> positions;
  for (std::size_t i = 0; i < next.size(); ++i) {
    next[i] = srf_manipulation::servo_step(next[i], wanted[i], passed, speed, how.max_acceleration);
    positions.push_back(next[i].position);
  }
  for (std::size_t i = 0; i < sent_.size(); ++i) before_[i] = sent_[i].position;
  blocked_ = way.step(goals_.joints(), positions);
  if (!blocked_.empty()) {  // 다 같이는 못 간다. 걸리지 않는 관절만 간다: 몸을 따라 미끄러져 지나가고, 하나도 못 가면 여기까지다
    positions = before_;
    for (std::size_t i = 0; i < next.size(); ++i) {
      positions[i] = next[i].position;
      if (std::abs(next[i].position - before_[i]) > kStep && way.step(goals_.joints(), positions).empty()) blocked_.clear();
      else positions[i] = before_[i], next[i] = {before_[i], 0.0};
    }
  }
  trail_.emplace_back(now, positions);
  while (now - trail_.front().first > kBack) trail_.pop_front();
  sent_ = std::move(next);  // 서 있는 동안에도 보낸다: 그래야 누가 팔을 가져간 것을 안다
  double seconds = kShortest;
  for (std::size_t i = 0; i < positions.size(); ++i) seconds = std::max(seconds, std::abs(positions[i] - measured.at(limits_[i].name)) / how.max_speed);
  return say(goals_.step(std::move(positions), seconds));
}

}  // namespace openarm
