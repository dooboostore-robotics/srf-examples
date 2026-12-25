#include "controllers/rl_nav_controller.hpp"

#include <algorithm>

namespace rl_recycling {

RlNavController::~RlNavController() {
  diagnostics_timer_.cancel();
  scan_subscription_.cancel();
  imu_subscription_.cancel();
  joint_subscription_.cancel();
}

void RlNavController::configure(srf_engine::Node& node, const std::string& name) {
  NavControllerPlugin::configure(node, name);
  rpp_.set_registry(registry_);
  rpp_.configure(node, name);
  const auto positive = [](double value) { return value > 0.0; };
  sensor_timeout_ = node.declare_parameter<double>(name + ".sensor_timeout", 0.35, positive);
  hold_current_ = node.declare_parameter<double>(name + ".hold_current", 0.30, positive);
  policy_folder_ = node.declare_parameter<std::string>(name + ".policy_folder", std::string(), {}, [this](const std::string& folder) { load_policy(enable_.value(), folder); });
  enable_ = node.declare_parameter<bool>(name + ".enable", false, {}, [this](const bool& on) { load_policy(on, policy_folder_.value()); });
  load_policy(enable_.value(), policy_folder_.value());
  scan_subscription_ = node.subscribe<srf_engine::msgs::LaserScan>("scan", [this](const srf_engine::msgs::LaserScan& scan) {
    std::lock_guard<std::mutex> lock(mutex_);
    sensors_.ranges = scan.ranges;
    scan_time_ = node_->now();
  }, srf_engine::QOS_SENSOR_DATA);
  imu_subscription_ = node.subscribe<srf_engine::msgs::Imu>("imu", [this](const srf_engine::msgs::Imu& imu) {
    std::lock_guard<std::mutex> lock(mutex_);
    sensors_.gyro = imu.angular_velocity.z;
    imu_time_ = node_->now();
  }, srf_engine::QOS_SENSOR_DATA);
  joint_subscription_ = node.subscribe<srf_engine::msgs::JointState>("joint_states", [this](const srf_engine::msgs::JointState& joints) {
    const auto i = static_cast<std::size_t>(std::find(joints.name.begin(), joints.name.end(), "gripper_left_joint") - joints.name.begin());
    if (i >= joints.effort.size()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    sensors_.holding = joints.effort[i] >= hold_current_.value();  // 미션이 쥐었다고 보는 것과 같은 값 (pick.hold_current_a)
    joint_time_ = node_->now();
  }, srf_engine::QOS_SENSOR_DATA);
  diagnostics_timer_ = node.create_timer(1.0, [this] { publish_diagnostics(); });
}

void RlNavController::load_policy(bool enable, const std::string& folder) {
  std::string error;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (enable) error = policy_.load(folder, nav_spec());
    load_error_ = reason_ = error;
    action_time_ = tick_time_ = -1e9;
  }
  if (!error.empty()) node_->logger().warn("주행 정책을 켰지만 RPP 로 달린다: %s", error.c_str());
}

std::string RlNavController::missing(const std::vector<srf_nav::Pose2>& path) const {
  const double oldest = node_->now() - sensor_timeout_.value();
  if (!policy_.loaded()) return load_error_;
  if (scan_time_ < oldest) return "scan 이 안 온다";
  if (sensors_.ranges.size() != 360) return "scan 이 360 줄이 아니다";
  if (imu_time_ < oldest) return "imu 가 안 온다";
  if (joint_time_ < oldest) return "joint_states 가 안 온다";
  if (path.size() < 2) return "길의 점이 둘보다 적다";
  return {};
}

srf_nav::Velocity RlNavController::compute_velocity_commands(const srf_nav::Pose2& pose, const srf_nav::Velocity& velocity, const std::vector<srf_nav::Pose2>& path,
                                                             const srf_nav::Costmap& costmap, double dt) {
  if (enable_.value()) {
    std::lock_guard<std::mutex> lock(mutex_);
    const double now = node_->now();
    const bool was_policy = reason_.empty();
    reason_ = missing(path);
    if (reason_.empty()) {
      if (now - tick_time_ > 0.5) sensors_.previous_action = {}, action_time_ = -1e9;  // 새로 달리기 시작했다
      tick_time_ = now;
      if (now - action_time_ > 1.0 / nav_spec().rate_hz - 1e-3) {
        sensors_.pose = pose, sensors_.velocity = velocity, sensors_.path = path;
        const auto action = policy_.run(nav_observation(sensors_));
        sensors_.previous_action = {action.at(0), action.at(1), sensors_.previous_action[0], sensors_.previous_action[1]};
        action_ = {action[0], action[1]};
        action_time_ = now;
        ++steps_;
      }
      policy_s_ += dt;
      local_plan_ = srf_nav::simulate(pose, action_.linear, action_.angular, 1.0, 0.1);
      return action_;
    }
    ++handovers_;
    handover_s_[reason_] += dt;
    if (was_policy || reason_ != last_handover_) ++handover_events_, warn_time_ = -1e9;
    last_handover_ = reason_;
    if (now - warn_time_ > 10.0) {
      warn_time_ = now;
      node_->logger().warn("주행 정책이 켜져 있지만 RPP 가 몬다: %s", reason_.c_str());
    }
  }
  const auto command = rpp_.compute_velocity_commands(pose, velocity, path, costmap, dt);
  local_plan_ = rpp_.local_plan();
  return command;
}

void RlNavController::publish_diagnostics() {
  srf_engine::msgs::DiagnosticStatus status;
  status.name = node_->name() + ": " + name_;
  status.hardware_id = "rl_nav_controller";
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool on = enable_.value();
    status.level = on && !reason_.empty() ? 1 : 0;
    status.message = !on ? "RPP: 꺼짐" : reason_.empty() ? "정책" : "RPP: " + reason_;
    status.values = {{"enable", on ? "true" : "false"}, {"policy", policy_.loaded() ? "loaded" : "none"}, {"steps", std::to_string(steps_)}, {"handovers", std::to_string(handovers_)},
                     {"handover_events", std::to_string(handover_events_)}, {"last_handover", last_handover_}, {"policy_s", std::to_string(policy_s_)}};
    double handover_s = 0.0;
    std::string reasons;
    for (const auto& [reason, seconds] : handover_s_) {
      handover_s += seconds;
      reasons += (reasons.empty() ? "" : " · ") + reason + " " + std::to_string(seconds).substr(0, 5) + " s";
    }
    status.values.push_back({"handover_s", std::to_string(handover_s)});
    status.values.push_back({"handover_reasons", reasons});
  }
  srf_engine::msgs::DiagnosticArray array;
  array.header.stamp = node_->now();
  array.status = {std::move(status)};
  node_->publish("diagnostics", std::move(array));
}

}  // namespace rl_recycling
