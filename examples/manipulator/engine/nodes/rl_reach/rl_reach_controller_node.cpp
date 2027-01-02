#include "engine/nodes/rl_reach/rl_reach_controller_node.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/urdf.hpp"

namespace manipulator {

namespace {
const std::vector<std::string> kJoints{"joint1", "joint2", "joint3", "joint4"};
const srf_engine::msgs::rcl_interfaces::ParameterDescriptor kReadOnly{.read_only = true};
constexpr double kForget = 0.5;  // s
}  // namespace

std::vector<float> reach_observation(const srf_manipulation::ArmChain& chain, const Joints& q, const ReachTarget& target, const std::array<float, 4>& previous) {
  const auto tip = chain.tcp(q);
  std::vector<float> out;
  for (const double v : {q[0], q[1], q[2], q[3], target.position.x - tip.x, target.position.y - tip.y, target.position.z - tip.z, target.pitch - (q[1] + q[2] + q[3])}) out.push_back(static_cast<float>(v));
  out.insert(out.end(), previous.begin(), previous.end());
  return out;
}

RlReachControllerNode::RlReachControllerNode(srf_engine::Context& context, srf_engine::device::Control& control, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : ControllerNode(context, control, std::move(name), std::move(parameters)) {
  const auto refuse = [this](const std::string& why) { throw std::runtime_error(this->name() + ": " + why); };
  for (const auto& joint : kJoints) {
    states_.push_back(state(joint + "/position"));
    if (!states_.back()) refuse(joint + "/position 인터페이스가 없다");
  }
  std::string error;
  const auto urdf = declare_parameter<std::string>("robot_description", "", kReadOnly).value();
  const auto chain = srf_manipulation::ArmChain::from_urdf(srf_engine::parse_urdf(urdf), "base_link", "end_effector_link", kJoints, error);
  if (!chain) refuse(error);
  chain_ = *chain;
  max_lead_ = declare_parameter<double>("max_lead", 0.2, kReadOnly).value();      // rad
  min_tip_z_ = declare_parameter<double>("min_tip_z", 0.02, kReadOnly).value();   // m, base_link
  if (max_lead_ <= 0.0) refuse("max_lead 는 0 보다 커야 한다");
  // 검사하는 동안 파라미터 저장소가 잠겨 있다: 거기서는 파일만 보고, 모델 (0.2 s) 은 값이 바뀐 뒤에 싣는다
  const auto policy = declare_parameter<std::string>("policy", "", [](const std::string& folder) { return folder.empty() || PolicyFolder::check(folder, reach_spec()).empty(); }, [this](const std::string& folder) { load(folder); }).value();
  if (!policy.empty()) load(policy);
  command_topic_ = declare_parameter<std::string>("command_topic", "arm_joint_command_policy", kReadOnly);
  const auto topic = declare_parameter<std::string>("target_topic", this->name() + "/target_pose", kReadOnly).value();
  subscription_ = subscribe<srf_engine::msgs::PoseStamped>(topic, [this](const srf_engine::msgs::PoseStamped& message) {
    if (message.header.frame_id != "base_link") return logger().warn("목표의 frame_id 는 base_link 여야 한다 (받은 것: %s)", message.header.frame_id.c_str());
    const auto forward = srf_engine::math::rotate(message.pose.orientation, {1.0, 0.0, 0.0});
    std::lock_guard<std::mutex> lock(mutex_);
    if (!goal_) {  // 팔을 쥔다: 지금 자세에서
      if (!policy_.loaded()) return logger().warn("정책이 없어 가지 않는다: 파라미터 policy 에 폴더를 준다");
      if (!this->control().read_ok()) return;
      wanted_ = measured(), action_ = {}, next_ = 0.0;
    }
    goal_ = ReachTarget{message.pose.position, std::atan2(-forward.z, std::hypot(forward.x, forward.y))};
    goal_time_ = now();
  }, srf_engine::QOS_COMMAND);
  join_loop();
}

void RlReachControllerNode::load(const std::string& folder) {
  PolicyFolder next;
  if (const auto why = next.load(folder, reach_spec()); !why.empty()) {
    logger().warn("정책을 못 읽었다 (%s): %s", folder.c_str(), why.c_str());
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  policy_ = std::move(next), action_ = {};
  logger().info("정책 %s", folder.c_str());
}

Joints RlReachControllerNode::measured() const {
  Joints q{};
  for (std::size_t i = 0; i < q.size(); ++i) q[i] = states_[i]->get();
  return q;
}

void RlReachControllerNode::update(double time, double period) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (goal_ && (time - goal_time_ > kForget || !control().read_ok())) goal_.reset();  // 놓는다: 다음 목표는 그때의 자세에서 시작한다
  if (!goal_) return;
  const Joints now = measured();
  if (time >= next_) {
    next_ = std::max(next_ + 1.0 / reach_spec().rate_hz, time);
    try {
      const auto out = policy_.run(reach_observation(chain_, now, *goal_, action_));
      std::copy_n(out.begin(), action_.size(), action_.begin());
    } catch (const std::exception& error) {
      logger().error("%s", error.what());
      return void(goal_.reset());
    }
  }
  Joints next = wanted_;
  for (std::size_t i = 0; i < next.size(); ++i)
    next[i] = std::clamp(std::clamp(wanted_[i] + action_[i] * period, now[i] - max_lead_, now[i] + max_lead_), chain_.lower[i], chain_.upper[i]);
  if (chain_.tcp(next).z >= std::min(min_tip_z_, chain_.tcp(wanted_).z)) wanted_ = next;  // 아래로 더 가는 것만 막는다
  srf_engine::msgs::JointState command;
  command.header.stamp = time, command.name = kJoints, command.position.assign(wanted_.begin(), wanted_.end());
  publish(command_topic_.value(), std::move(command), srf_engine::QOS_COMMAND);
}

}  // namespace manipulator
