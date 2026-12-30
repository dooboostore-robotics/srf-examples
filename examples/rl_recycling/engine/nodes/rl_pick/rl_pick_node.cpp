#include "nodes/rl_pick/rl_pick_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_engine/util/json.hpp"

namespace rl_recycling {
namespace {
constexpr double kPositionTolerance = 0.002;  // m, 내리기를 알아볼 때 (미션은 같은 수를 그대로 보낸다)
constexpr double kJointTolerance = 0.03;      // rad, 다 내려왔다
constexpr double kSettled = 0.003;            // rad, 0.25 s 동안 이보다 덜 움직였으면 섰다 (손가락이 바닥 · 물건에 닿으면 목표까지 못 간다)
constexpr double kTipTolerance = 0.02;        // m, 섰을 때 손끝이 이 안이면 내려온 것
const std::vector<std::string> kJoints{"joint1", "joint2", "joint3", "joint4"};

RlPickNode::Result failure(int code, std::string message) {
  RlPickNode::Result result;
  result.error_code = code;
  result.error_msg = std::move(message);
  return result;
}
}  // namespace

RlPickNode::RlPickNode(srf_engine::Context& context, std::string name, std::map<std::string, srf_engine::ParamValue> parameters, const std::string& urdf_path,
                       const std::string& srdf_path)
    : Node(context, std::move(name), std::move(parameters)), collision_(urdf_path, srdf_path) {
  const std::function<bool(const double&)> positive = [](const double& value) { return value > 0.0; };
  enable_ = declare_parameter<bool>("enable", false);
  rate_ = declare_parameter<double>("rate", 20.0, positive);
  descend_speed_ = declare_parameter<double>("descend_speed", 0.08, positive);
  max_time_ = declare_parameter<double>("max_time", 6.0, positive);
  joint_state_timeout_ = declare_parameter<double>("joint_state_timeout", 0.35, positive);
  release_time_ = declare_parameter<double>("release_time", 1.1, positive);
  grip_open_ = declare_parameter<double>("grip_open", 0.0175);
  pre_grasp_m_ = declare_parameter<double>("pre_grasp_m", 0.08, positive);
  min_tcp_z_ = declare_parameter<double>("min_tcp_z", -0.005);
  base_action_ = declare_parameter<std::string>("base_action", std::string("move_action_base"), srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  const auto lower = declare_parameter<std::vector<double>>("lower_limits", {-3.14159, -1.5, -1.5, -1.79}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}).value();
  const auto upper = declare_parameter<std::vector<double>>("upper_limits", {3.14159, 1.5, 1.4, 2.04}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}).value();
  if (lower.size() != 4 || upper.size() != 4) throw std::runtime_error(this->name() + ": lower_limits · upper_limits 는 네 개다");

  std::ifstream file(urdf_path);
  std::ostringstream urdf;
  urdf << file.rdbuf();
  std::string error;
  chain_ = srf_manipulation::ArmChain::from_urdf(srf_engine::parse_urdf(urdf.str()), "base_link", "end_effector_link", kJoints, error);
  if (!chain_) throw std::runtime_error(this->name() + ": " + error);
  std::copy(lower.begin(), lower.end(), chain_->lower.begin());
  std::copy(upper.begin(), upper.end(), chain_->upper.begin());

  subscribe<srf_engine::msgs::JointState>("joint_states", [this](const srf_engine::msgs::JointState& message) {
    Joints joints{};
    std::size_t found = 0;
    for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i)
      if (const auto it = std::find(kJoints.begin(), kJoints.end(), message.name[i]); it != kJoints.end() && std::isfinite(message.position[i]))
        joints[static_cast<std::size_t>(it - kJoints.begin())] = message.position[i], ++found;
    if (found != 4) return;
    std::lock_guard<std::mutex> lock(mutex_);
    measured_ = joints, measured_at_ = now();
  });
  // MoveIt 의 정지 토픽 (팔 멈추기 · E-STOP): 받은 goal 을 모두 취소한다. 내리기는 move_group 을 안 거치니 여기서도 듣는다
  subscribe<srf_engine::msgs::String>("trajectory_execution_event", [this](const srf_engine::msgs::String& event) {
    if (event.data != "stop" || !action_) return;
    (void)this->context().services().call<srf_engine::CancelGoalRequest, srf_engine::CancelGoalResponse>(action_->name() + "/cancel_goal", {});
  }, srf_engine::QOS_DEFAULT);
  create_timer(1.0, [this] { publish_diagnostics(); });
  base_ = std::make_unique<srf_engine::ActionClient<Goal, Feedback, Result>>(*this, base_action_.value());
  action_ = std::make_unique<srf_engine::ActionServer<Goal, Feedback, Result>>(
      *this, srf_manipulation::MOVE_ACTION, [this](Handle& handle) { return execute(handle); }, [this](const Goal&) { return !busy_.load(); });
}

RlPickNode::~RlPickNode() {
  stopping_ = true;
  shutdown();
  action_->shutdown();
  base_->shutdown();
}

RlPickNode::Result RlPickNode::execute(Handle& handle) {
  struct Busy {
    std::atomic<bool>& flag;
    explicit Busy(std::atomic<bool>& f) : flag(f) { flag = true; }
    ~Busy() { flag = false; }
  } busy(busy_);
  const Goal& goal = handle.goal();
  if (is_descend(goal)) {
    if (!counted_) ++attempts_, counted_ = true;
    const auto& pose = goal.target_pose.pose;
    srf_engine::Json seen = srf_engine::Json::object();
    seen["stamp"] = now(), seen["x"] = pose.position.x, seen["y"] = pose.position.y, seen["z"] = pose.position.z;
    seen["pitch"] = srf_engine::math::to_rpy(pose.orientation).pitch;
    publish<srf_engine::msgs::String>("rl_pick/descend", srf_engine::msgs::String{seen.dump()});  // 미션이 본 물건 자리 (base_link) — 꺼져 있어도 낸다
    return enable_.value() ? descend(handle) : forward(handle);
  }
  above_.reset();
  Result result = forward(handle);
  if (result.error_code == Result::NONE && goal.joint_goal.empty() && goal.preset.empty() && !goal.plan_only && std::abs(goal.grip - grip_open_.value()) < 1e-6)
    above_ = goal.target_pose.pose.position, counted_ = false;
  return result;
}

bool RlPickNode::is_descend(const Goal& goal) const {
  if (!above_ || goal.grip >= 0.0 || !goal.joint_goal.empty() || !goal.preset.empty() || goal.plan_only) return false;
  const auto& p = goal.target_pose.pose.position;
  return std::hypot(p.x - above_->x, p.y - above_->y) < kPositionTolerance && std::abs(above_->z - p.z - pre_grasp_m_.value()) < kPositionTolerance;
}

RlPickNode::Result RlPickNode::forward(Handle& handle) {
  const auto base = base_->send_goal(handle.goal(), [&handle](const Feedback& feedback) { handle.publish_feedback(feedback); });
  srf_engine::ActionResult result;
  bool canceled = false;
  while ((result = base->result(0.02)).status == srf_engine::GoalStatus::Accepted)
    if (handle.is_cancel_requested() && !canceled) canceled = base->cancel();
  const auto* value = std::any_cast<Result>(&result.result);
  if (value == nullptr) throw std::runtime_error(base_action_.value() + " 가 결과 없이 끝났다");
  return *value;
}

std::string RlPickNode::blocked(const Joints& joints) const {
  for (std::size_t i = 0; i < 4; ++i)
    if (!(joints[i] >= chain_->lower[i] && joints[i] <= chain_->upper[i])) return kJoints[i] + " 한도 밖";
  if (chain_->tcp(joints).z < min_tcp_z_.value()) return "손끝이 바닥 아래 (min_tcp_z)";
  const auto contacts = collision_.contacts({{"joint1", joints[0]}, {"joint2", joints[1]}, {"joint3", joints[2]}, {"joint4", joints[3]},
                                             {"gripper_left_joint", grip_open_.value()}, {"gripper_right_joint", grip_open_.value()}});
  for (const auto& contact : contacts) {
    const bool floor = contact.a == "floor" || contact.b == "floor";
    const bool finger = contact.a.rfind("gripper_", 0) == 0 || contact.b.rfind("gripper_", 0) == 0;
    if (!(floor && finger)) return "부딪힌다: " + contact.a + " ↔ " + contact.b;  // 손가락 끝은 바닥에 닿아도 된다 — 누운 것은 바닥 위 0.8 ~ 3 cm 에서 쥔다
  }
  return {};
}

RlPickNode::Result RlPickNode::descend(Handle& handle) {
  ++intercepted_;
  const auto end = [this](Result result) {
    if (result.error_code != Result::NONE) {
      ++failed_;
      logger().warn("RlPick: 내리기 실패 — %s", result.error_msg.c_str());
    }
    std::lock_guard<std::mutex> lock(mutex_);
    last_ = result.error_code == Result::NONE ? "내렸다" : result.error_msg;
    return result;
  };
  const auto fresh = [this]() -> std::optional<Joints> {
    std::lock_guard<std::mutex> lock(mutex_);
    return measured_ && now() - measured_at_ <= joint_state_timeout_.value() ? measured_ : std::nullopt;
  };
  const auto start = fresh();
  if (!start) return ++stale_, end(failure(Result::CONTROLLER_FAILED, "joint_states 가 낡았다"));

  // 손끝 직선 + 손목 각을 고르게 바꾸며 내려가는 관절 길. 움직이기 전에 끝까지 본다 — 안 되면 미션이 다른 손목 각으로 다시 보낸다
  const auto& pose = handle.goal().target_pose.pose;
  const auto from = chain_->tcp(*start);
  const double from_pitch = chain_->pitch_down(*start), to_pitch = srf_engine::math::to_rpy(pose.orientation).pitch;
  const double distance = std::hypot(pose.position.x - from.x, pose.position.y - from.y, pose.position.z - from.z);
  const int steps = std::max(1, static_cast<int>(std::ceil(distance / descend_speed_.value() * rate_.value())));
  std::vector<Joints> path;
  srf_manipulation::Joints seed = *start;
  for (int i = 1; i <= steps; ++i) {
    const double s = static_cast<double>(i) / steps;
    const srf_engine::msgs::Vector3 tip{from.x + s * (pose.position.x - from.x), from.y + s * (pose.position.y - from.y), from.z + s * (pose.position.z - from.z)};
    std::string why;
    if (!chain_->ik(tip, from_pitch + s * (to_pitch - from_pitch), seed, seed, why)) return end(failure(Result::PLANNING_FAILED, "IK: " + why));
    if (why = blocked(seed); !why.empty()) return end(failure(Result::PLANNING_FAILED, why));
    path.push_back(seed);
  }

  const double began = now();
  Joints still = *start;
  double still_at = began;
  std::string stopped;
  int code = Result::NONE;
  for (std::size_t i = 0;; ++i) {
    const auto joints = fresh();
    if (handle.is_cancel_requested() || stopping_) code = Result::CANCELLED, stopped = "취소";
    else if (!joints) ++stale_, code = Result::CONTROLLER_FAILED, stopped = "joint_states 가 낡았다";
    else if (now() - began > max_time_.value()) code = Result::CONTROLLER_FAILED, stopped = "max_time 안에 못 내려왔다";
    if (code != Result::NONE) break;
    if (i >= path.size()) {
      double off = 0.0;
      for (std::size_t k = 0; k < 4; ++k) off = std::max(off, std::abs((*joints)[k] - path.back()[k]));
      if (off < kJointTolerance) break;
      double moved = 0.0;
      for (std::size_t k = 0; k < 4; ++k) moved = std::max(moved, std::abs((*joints)[k] - still[k]));
      if (moved > kSettled) still = *joints, still_at = now();
      if (now() - still_at > 0.25) {
        const auto tip = chain_->tcp(*joints);
        const double error = std::hypot(tip.x - pose.position.x, tip.y - pose.position.y, tip.z - pose.position.z);
        if (error < kTipTolerance) break;
        code = Result::CONTROLLER_FAILED, stopped = "손끝이 목표에서 " + std::to_string(static_cast<int>(error * 1000.0)) + " mm 떨어져 섰다";
        break;
      }
    }
    const Joints& next = path[std::min(i, path.size() - 1)];
    srf_engine::msgs::JointState target;
    target.header.stamp = now();
    target.name = kJoints;
    target.position.assign(next.begin(), next.end());
    publish("arm_servo/joint_target", std::move(target), srf_engine::QOS_COMMAND);
    handle.publish_feedback(Feedback{std::min(1.0, static_cast<double>(i + 1) / static_cast<double>(path.size())), "descend"});
    sleep(1.0 / rate_.value());
  }
  sleep(release_time_.value());  // arm_servo 가 놓고 mux 가 MoveIt 으로 넘길 때까지 — 그 전에 답하면 다음 궤적의 앞이 묻힌다
  return end(code == Result::NONE ? Result{} : failure(code, stopped));
}

void RlPickNode::sleep(double seconds) const {
  const double until = now() + seconds;
  while (now() < until && !stopping_) std::this_thread::sleep_for(std::chrono::milliseconds(1));
}

void RlPickNode::publish_diagnostics() {
  srf_engine::msgs::DiagnosticStatus status;
  status.name = name() + ": pick";
  status.hardware_id = "rl_pick";
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status.message = enable_.value() ? "곧은 내리기" + (last_.empty() ? std::string() : " — " + last_) : "꺼짐: move_group 으로 넘긴다";
  }
  status.values = {{"enable", enable_.value() ? "true" : "false"}, {"attempts", std::to_string(attempts_)}, {"intercepted", std::to_string(intercepted_)},
                   {"failed", std::to_string(failed_)}, {"stale", std::to_string(stale_)}};
  srf_engine::msgs::DiagnosticArray array;
  array.header.stamp = now();
  array.status = {std::move(status)};
  publish("diagnostics", std::move(array));
}

}  // namespace rl_recycling
