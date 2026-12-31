#include "engine/picking/arm_client.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "opencr_srf/nodes/e_stop_node.hpp"

namespace openarm_recycling {

using srf_manipulation::Joints;

ArmClient::ArmClient(srf_engine::Context& context, const std::string& side, std::vector<std::string> joints, double most, Sag sag)
    : context_(context),
      joints_(std::move(joints)),
      finger_("openarm_" + side + "_finger_joint1"),
      arm_(context, side + "_joint_trajectory_controller", joints_),
      gripper_(context, side + "_gripper_controller", {finger_}),
      most_(most),
      weight_(sag ? std::move(sag) : [n = joints_.size()](const Joints&) { return Joints(n, 0.0); }),
      sag_(joints_.size(), 0.0),
      sent_sag_(joints_.size(), 0.0),
      last_sag_(sent_sag_) {
  joint_states_ = context.topics().subscribe<srf_engine::msgs::JointState>("joint_states", [this](const srf_engine::msgs::JointState& state) {
    const std::lock_guard lock(mutex_);
    for (std::size_t i = 0; i < state.name.size() && i < state.position.size(); ++i) pose_[state.name[i]] = state.position[i];
    for (std::size_t i = 0; i < state.name.size() && i < state.velocity.size(); ++i) velocity_[state.name[i]] = state.velocity[i];
  });
  arm_state_ = context.topics().subscribe<State>(side + "_joint_trajectory_controller/state", [this](const State& state) {
    const std::lock_guard lock(mutex_);
    state_ = state;
    Joints behind(state.error.positions.begin(), state.error.positions.end());
    const auto known = weight_({state.actual.positions.begin(), state.actual.positions.end()});
    for (std::size_t j = 0; j < behind.size() && j < known.size(); ++j) behind[j] -= known[j];
    if (behind.size() == joints_.size()) lag_.update(state.header.stamp, {state.desired.positions.begin(), state.desired.positions.end()}, behind);
  });
  e_stop_ = context.topics().subscribe<srf_engine::msgs::Bool>(opencr_srf::E_STOP_TOPIC_NAME, [this](const srf_engine::msgs::Bool& on) {
    const std::lock_guard lock(mutex_);
    pressed_ = pressed_ || on.data;
  }, srf_engine::QOS_LATCHED);
  e_stop_press_ = context.topics().subscribe<srf_engine::msgs::String>(opencr_srf::E_STOP_PRESS_TOPIC_NAME, [this](const srf_engine::msgs::String& press) {
    const std::lock_guard lock(mutex_);
    pressed_ = pressed_ || (press_ && *press_ != press.data);  // 눌렸다 곧 풀린 것은 이름에만 남는다
    press_ = press.data;
  }, srf_engine::QOS_LATCHED);
}

bool ArmClient::ready() const {
  const std::lock_guard lock(mutex_);
  return state_.desired.positions.size() == joints_.size() && pose_.contains(finger_) && std::all_of(joints_.begin(), joints_.end(), [&](const auto& joint) { return pose_.contains(joint); });
}

std::map<std::string, double> ArmClient::pose() const {
  const std::lock_guard lock(mutex_);
  return pose_;
}

bool ArmClient::still() const {
  constexpr double kStill = 0.03;  // rad/s: 무게에 흔들리는 만큼은 봐준다
  const std::lock_guard lock(mutex_);
  return std::all_of(joints_.begin(), joints_.end(), [&](const auto& joint) { const auto found = velocity_.find(joint); return found == velocity_.end() || std::abs(found->second) < kStill; });
}

Joints ArmClient::begin() {
  const std::lock_guard lock(mutex_);
  Joints out{state_.desired.positions.begin(), state_.desired.positions.end()};
  sent_sag_ = weight_(out);
  for (auto& sag : sent_sag_) sag = -sag;  // 아직 아무것도 더하지 않았다
  return out;
}

double ArmClient::lag() const {
  const std::lock_guard lock(mutex_);
  return lag_.seconds();
}

double ArmClient::finger() const {
  const std::lock_guard lock(mutex_);
  return pose_.at(finger_);
}

void ArmClient::measure_sag() {
  const std::lock_guard lock(mutex_);
  sag_.assign(state_.error.positions.begin(), state_.error.positions.end());
  const auto known = weight_({state_.actual.positions.begin(), state_.actual.positions.end()});
  for (std::size_t j = 0; j < sag_.size(); ++j) sag_[j] -= known[j];
}

double ArmClient::soonest(double way) const {
  constexpr double kCheck = 0.15;  // s: 제어기가 길을 보는 시간. 이보다 늦게 보내면 거절되어 1 초 넘게 선다
  constexpr double kLonger = 0.02;  // s: 길의 1 초마다 더 본다 (두 팔의 길을 함께 볼 때 잰 값의 위)
  return context_.now() + kCheck + kLonger * way + lag();
}

std::string ArmClient::move(const Motion& motion, double when) {
  if (!trouble().empty()) return trouble_;  // 보내기 직전에 선 것을 버리지 않는다
  constexpr double kFirst = 0.15;  // s: 첫 점. 제어기는 시킨 자리에서 첫 점까지 곧게 잇는다
  constexpr double kBlend = 0.6;   // s: 새로 잰 처짐으로 옮겨 가는 시간
  if (when > 0.0) when = std::max(when, soonest());
  auto from = motion.points.front();  // 첫 점까지의 빠르기를 셀 자리: 때를 정한 길은 앞의 길이 데려다 놓을 곳, 아니면 지금 잰 곳
  const auto begins = weight_(from);
  const auto measured = pose();
  auto told = from;  // 제어기가 지금 시키는 자리: 손이 걸렸으면 잰 자리에서 멀다
  if (const std::lock_guard lock(mutex_); when <= 0.0) told.assign(state_.desired.positions.begin(), state_.desired.positions.end());
  for (std::size_t j = 0; j < joints_.size(); ++j) from[j] = when > 0.0 ? from[j] + begins[j] + sent_sag_[j] : measured.at(joints_[j]);
  openarm_srf::ArmGoals::Goal goal;
  if (when > 0.0) goal.trajectory.header.stamp = when - lag();
  goal.trajectory.joint_names = joints_;
  for (std::size_t k = 0; k < motion.points.size(); ++k) {
    const double t = motion.times[k];
    srf_engine::msgs::control::JointTrajectoryPoint point;
    point.positions = motion.points[k];
    const auto known = weight_(motion.points[k]);
    double soonest = kFirst;
    for (std::size_t j = 0; j < joints_.size(); ++j) {
      point.positions[j] += known[j] + sent_sag_[j] + (sag_[j] - sent_sag_[j]) * std::min(1.0, t / kBlend);
      soonest = std::max(soonest, std::max(std::abs(point.positions[j] - from[j]), when > 0.0 ? 0.0 : std::abs(point.positions[j] - told[j])) / most_);  // 제어기는 잰 자리에서 첫 점까지의 빠르기도 본다. 처진 만큼이 더 들어 있다
    }
    if (goal.trajectory.points.empty() && t < soonest && k + 1 < motion.points.size()) continue;
    point.time_from_start = goal.trajectory.points.empty() ? std::max(t, soonest) : t;
    goal.trajectory.points.push_back(std::move(point));
  }
  const auto handle = arm_.client().send_goal(goal);
  if (!handle->accepted()) return refused_late_ = false, trouble_ = "the arm did not take the goal";
  static_cast<void>(handle->result(0.05));  // 거절은 바로 온다. 길이 받아들여지면 끝날 때까지 안 온다
  arm_.add(handle);
  if (const auto why = trouble(); !why.empty()) {
    if (refused_late_) trouble_.clear(), refused_late_ = false;  // 이 길만 안 된다: 늦지 않았다
    else halt();                                                 // 로봇이 섰다. 그새 풀렸어도 이 길로 가지 않게
    return why;
  }
  left_ = when > 0.0 ? when : context_.now();
  last_sag_ = sent_sag_;
  for (std::size_t j = 0; j < joints_.size(); ++j) sent_sag_[j] += (sag_[j] - sent_sag_[j]) * std::min(1.0, motion.end() / kBlend);
  return {};
}

std::string ArmClient::grip(double opening) {
  if (stopped()) return trouble_;
  constexpr double kSpeed = 0.085;  // m/s. 제어기의 한계는 0.1
  gripper_.forget();  // 앞의 손짓이 어떻게 끝났든 이것을 시킨다
  const double way = std::max(std::abs(opening - finger()), std::abs(opening - std::exchange(told_, opening)));  // 쥐는 손은 시킨 자리가 잰 자리보다 멀다
  return gripper_.step({opening}, std::max(0.1, way / kSpeed));
}

const std::string& ArmClient::trouble() {
  if (!trouble_.empty() && !refused_late_) return trouble_;
  auto why = arm_.trouble();
  if (const std::lock_guard lock(mutex_); why.empty() && pressed_) why = "the E-STOP was pressed";
  if (!why.empty()) return refused_late_ = false, trouble_ = std::move(why);
  if (trouble_.empty()) trouble_ = arm_.refused(), refused_late_ = !trouble_.empty();
  return trouble_;
}

Joints ArmClient::resume() {
  if (refused_late_) sent_sag_ = last_sag_, trouble_.clear(), refused_late_ = false;  // 선 까닭은 안 지운다
  const std::lock_guard lock(mutex_);
  Joints out{state_.desired.positions.begin(), state_.desired.positions.end()};
  const auto known = weight_(out);
  for (std::size_t j = 0; j < out.size(); ++j) out[j] -= known[j] + sent_sag_[j];
  return out;
}

}  // namespace openarm_recycling
