#include "engine/controllers/rl_reach_controller.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/urdf.hpp"

namespace manipulator {

namespace {
const std::vector<std::string> kJoints{"joint1", "joint2", "joint3", "joint4"};
const srf_engine::msgs::rcl_interfaces::ParameterDescriptor kReadOnly{.read_only = true};
}  // namespace

std::vector<float> reach_observation(const srf_manipulation::ArmChain& chain, const Joints& q, const ReachTarget& target, const std::array<float, 4>& previous) {
  const auto tip = chain.tcp(q);
  std::vector<float> out;
  for (const double v : {q[0], q[1], q[2], q[3], target.position.x - tip.x, target.position.y - tip.y, target.position.z - tip.z, target.pitch - (q[1] + q[2] + q[3])}) out.push_back(static_cast<float>(v));
  out.insert(out.end(), previous.begin(), previous.end());
  return out;
}

bool RlReachController::on_init(srf_control::ControllerContext& context) {
  if (!Controller::on_init(context)) return false;
  auto& node = *context.node;
  const std::string& name = context.name;
  for (const auto& joint : kJoints) {
    states_.push_back(context.state(joint + "/position")), commands_.push_back(context.command(joint + "/position"));
    if (!states_.back() || !commands_.back()) return node.logger().error("%s: %s/position 인터페이스가 없다", name.c_str(), joint.c_str()), false;
  }
  std::string error;
  const auto urdf = node.declare_parameter<std::string>(name + ".robot_description", "", kReadOnly).value();
  const auto chain = srf_manipulation::ArmChain::from_urdf(srf_engine::parse_urdf(urdf), "base_link", "end_effector_link", kJoints, error);
  if (!chain) return node.logger().error("%s: %s", name.c_str(), error.c_str()), false;
  chain_ = *chain;
  max_lead_ = node.declare_parameter<double>(name + ".max_lead", 0.2, kReadOnly).value();      // rad
  min_tip_z_ = node.declare_parameter<double>(name + ".min_tip_z", 0.02, kReadOnly).value();   // m, base_link
  if (max_lead_ <= 0.0) return node.logger().error("%s: max_lead 는 0 보다 커야 한다", name.c_str()), false;
  // 검사하는 동안 파라미터 저장소가 잠겨 있다: 거기서는 파일만 보고, 모델 (0.2 s) 은 값이 바뀐 뒤에 싣는다
  const auto policy = node.declare_parameter<std::string>(name + ".policy", "", [](const std::string& folder) { return folder.empty() || PolicyFolder::check(folder, reach_spec()).empty(); }, [this](const std::string& folder) { load(folder); }).value();
  if (!policy.empty()) load(policy);
  const auto topic = node.declare_parameter<std::string>(name + ".target_topic", name + "/target_pose", kReadOnly).value();
  subscription_ = node.subscribe<srf_engine::msgs::PoseStamped>(topic, [this](const srf_engine::msgs::PoseStamped& message) {
    if (message.header.frame_id != "base_link") return context_->node->logger().warn("%s: 목표의 frame_id 는 base_link 여야 한다 (받은 것: %s)", context_->name.c_str(), message.header.frame_id.c_str());
    const auto forward = srf_engine::math::rotate(message.pose.orientation, {1.0, 0.0, 0.0});
    std::lock_guard<std::mutex> lock(mutex_);
    goal_ = ReachTarget{message.pose.position, std::atan2(-forward.z, std::hypot(forward.x, forward.y))};
  }, srf_engine::QOS_COMMAND);
  return true;
}

void RlReachController::load(const std::string& folder) {
  PolicyFolder next;
  if (const auto why = next.load(folder, reach_spec()); !why.empty()) {
    context_->node->logger().warn("%s: 정책을 못 읽었다 (%s): %s", context_->name.c_str(), folder.c_str(), why.c_str());
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  policy_ = std::move(next), action_ = {};
  context_->node->logger().info("%s: 정책 %s", context_->name.c_str(), folder.c_str());
}

Joints RlReachController::measured() const {
  Joints q{};
  for (std::size_t i = 0; i < q.size(); ++i) q[i] = states_[i]->get();
  return q;
}

bool RlReachController::on_activate() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!policy_.loaded()) return context_->node->logger().error("%s: 정책이 없어 켜지 않는다", context_->name.c_str()), false;
  if (!context_->hardware->read_ok()) return context_->node->logger().error("%s: 팔을 못 읽어 켜지 않는다", context_->name.c_str()), false;
  wanted_ = measured(), action_ = {}, goal_.reset(), next_ = 0.0;
  return true;
}

void RlReachController::update(double time, double period) {
  std::lock_guard<std::mutex> lock(mutex_);
  const Joints now = measured();
  if (!context_->hardware->read_ok()) return void(wanted_ = now);  // 끊겼다: 돌아오면 그 자리에서 다시 시작한다
  if (goal_ && time >= next_) {
    next_ = std::max(next_ + 1.0 / reach_spec().rate_hz, time);
    try {
      const auto out = policy_.run(reach_observation(chain_, now, *goal_, action_));
      std::copy_n(out.begin(), action_.size(), action_.begin());
    } catch (const std::exception& error) {
      context_->node->logger().error("%s: %s", context_->name.c_str(), error.what());
      action_ = {}, goal_.reset();
    }
  }
  Joints next = wanted_;
  for (std::size_t i = 0; i < next.size(); ++i)
    next[i] = std::clamp(std::clamp(wanted_[i] + action_[i] * period, now[i] - max_lead_, now[i] + max_lead_), chain_.lower[i], chain_.upper[i]);
  if (chain_.tcp(next).z >= std::min(min_tip_z_, chain_.tcp(wanted_).z)) wanted_ = next;  // 아래로 더 가는 것만 막는다
  for (std::size_t i = 0; i < next.size(); ++i) commands_[i]->set(wanted_[i]);
}

std::vector<std::string> RlReachController::command_interface_names() const {
  std::vector<std::string> names;
  for (const auto& joint : kJoints) names.push_back(joint + "/position");
  return names;
}

}  // namespace manipulator
