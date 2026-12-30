#include "engine/picking/arm_client.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "opencr_srf/nodes/e_stop_node.hpp"

namespace openarm_recycling {

using srf_manipulation::Joints;

ArmClient::ArmClient(srf_engine::Context& context, const std::string& side, std::vector<std::string> joints, Sag sag)
    : context_(context),
      joints_(std::move(joints)),
      finger_("openarm_" + side + "_finger_joint1"),
      arm_(context, side + "_joint_trajectory_controller", joints_),
      gripper_(context, side + "_gripper_controller", {finger_}),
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

std::map<std::string, double> ArmClient::velocity() const {
  const std::lock_guard lock(mutex_);
  return velocity_;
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

std::string ArmClient::move(const Motion& motion) {
  if (!trouble().empty()) return trouble_;  // 보내기 직전에 선 것을 버리지 않는다
  constexpr double kFirst = 0.15;  // s: 첫 점. 제어기는 시킨 자리에서 첫 점까지 곧게 잇는다
  constexpr double kBlend = 0.6;   // s: 새로 잰 처짐으로 옮겨 가는 시간
  constexpr double kSpeed = 0.9;   // rad/s: 제어기는 잰 자리에서 첫 점까지의 빠르기도 본다. 처진 만큼이 더 들어 있다
  const auto measured = pose();
  openarm_srf::ArmGoals::Goal goal;
  goal.trajectory.joint_names = joints_;
  for (std::size_t k = 0; k < motion.points.size(); ++k) {
    const double t = motion.times[k];
    srf_engine::msgs::control::JointTrajectoryPoint point;
    point.positions = motion.points[k];
    const auto known = weight_(motion.points[k]);
    double soonest = kFirst;
    for (std::size_t j = 0; j < joints_.size(); ++j) {
      point.positions[j] += known[j] + sent_sag_[j] + (sag_[j] - sent_sag_[j]) * std::min(1.0, t / kBlend);
      soonest = std::max(soonest, std::abs(point.positions[j] - measured.at(joints_[j])) / kSpeed);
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
  last_sag_ = sent_sag_;
  for (std::size_t j = 0; j < joints_.size(); ++j) sent_sag_[j] += (sag_[j] - sent_sag_[j]) * std::min(1.0, motion.end() / kBlend);
  return {};
}

std::string ArmClient::grip(double opening) {
  if (stopped()) return trouble_;
  constexpr double kSpeed = 0.085;  // m/s. 제어기의 한계는 0.1
  gripper_.forget();  // 앞의 손짓이 어떻게 끝났든 이것을 시킨다
  // 제어기는 시킨 자리에서 잇는다: 물건을 쥐면 손가락은 물건에서 서 있고 시킨 자리는 더 안쪽이다. 그 자리는 손가락과 마지막 목표 사이다
  const double way = std::max(std::abs(opening - finger()), std::abs(opening - gripped_));
  gripped_ = opening;
  return gripper_.step({opening}, std::max(0.1, way / kSpeed));
}

std::string ArmClient::follow(const Joints& q, double seconds) {
  if (stopped()) return trouble_;  // 보내기 직전에 선 것 · 눌린 것도 남는다: 까닭은 지워지지 않는다
  skip_refused();
  if (arm_.full()) return {};
  return trouble_ = arm_.step({q.begin(), q.end()}, seconds);
}

void ArmClient::skip_refused() {
  if (trouble().empty() || !refused_late_) return;
  ++skipped_, trouble_.clear(), refused_late_ = false;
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
