#include "nodes/leader_follower/leader_follower_node.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "nodes/torque/torque_node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/json.hpp"

namespace physical_ai {

using srf_engine::msgs::JointState;
using srf_engine::msgs::SetBoolRequest;
using srf_engine::msgs::SetBoolResponse;
using srf_engine::msgs::String;

namespace {
constexpr const char* kCommandTopic = "arm_joint_command";
constexpr const char* kBaseTopic = "cmd_vel_leader";
constexpr const char* kStateTopic = "leader_follower/state";
constexpr std::size_t kGripper = 4;
bool positive(double value) { return value > 0.0; }
bool not_negative(double value) { return value >= 0.0; }
bool five(const std::vector<double>& value) { return value.size() == 5; }
double toward(double from, double to, double step) { return from + std::clamp(to - from, -step, step); }
}  // namespace

LeaderFollowerNode::LeaderFollowerNode(srf_engine::Context& context, srf_engine::Context& leader, std::string name,
                                       std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      joints_(declare_parameter<std::vector<std::string>>("joints", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"},
                                                          srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true},
                                                          [](const std::vector<std::string>& value) { return value.size() == kJoints; })),
      // OpenMANIPULATOR-X 순정 한계 (open_manipulator_x.urdf 와 같다)
      lower_limits_(declare_parameter<std::vector<double>>("lower_limits", std::vector<double>{-2.8274, -1.7907, -0.9425, -1.7907, -0.010}, five)),
      upper_limits_(declare_parameter<std::vector<double>>("upper_limits", std::vector<double>{2.8274, 1.5708, 1.3823, 2.0420, 0.019}, five)),
      align_speed_(declare_parameter<double>("align_speed", 0.3, positive)),                  // rad/s
      align_gripper_speed_(declare_parameter<double>("align_gripper_speed", 0.01, positive)),  // m/s
      align_tolerance_(declare_parameter<double>("align_tolerance", 0.1, positive)),          // rad — 팔로워의 잰 관절이 이 안에 들면 1:1
      max_joint_speed_(declare_parameter<double>("max_joint_speed", 1.4, positive)),          // rad/s — 펌웨어의 관절 프로파일 (1.44) 보다 조금 아래
      max_gripper_speed_(declare_parameter<double>("max_gripper_speed", 0.1, positive)),      // m/s
      gripper_closing_(declare_parameter<double>("gripper_closing", 0.005, positive)),        // m
      wheel_radius_(declare_parameter<double>("wheel_radius", 0.033, positive)),
      wheel_separation_(declare_parameter<double>("wheel_separation", 0.287, positive)),
      max_linear_speed_(declare_parameter<double>("max_linear_speed", 0.22, positive)),
      max_angular_speed_(declare_parameter<double>("max_angular_speed", 1.0, positive)),
      max_linear_accel_(declare_parameter<double>("max_linear_accel", 1.0, positive)),
      max_angular_accel_(declare_parameter<double>("max_angular_accel", 4.0, positive)),
      linear_deadband_(declare_parameter<double>("linear_deadband", 0.005, not_negative)),    // m/s — XM430 속도 한 칸 (0.229 rpm) 은 0.8 mm/s
      angular_deadband_(declare_parameter<double>("angular_deadband", 0.03, not_negative)),   // rad/s — 같은 한 칸은 0.0055
      leader_timeout_(declare_parameter<double>("leader_timeout", 0.2, positive)) {
  switch_topic(kCommandTopic, {.parameter = "enable_command", .warning = "팔이 리더를 따라가지 않는다"});
  switch_topic(kBaseTopic, {.parameter = "enable_cmd_vel", .warning = "바퀴가 리더를 따라가지 않는다"});
  create_service<SetBoolRequest, SetBoolResponse>(this->name() + "/enable_arm", [this](const SetBoolRequest& request) { return enable_arm(request.data); });
  create_service<SetBoolRequest, SetBoolResponse>(this->name() + "/enable_base", [this](const SetBoolRequest& request) { return enable_base(request.data); });

  subscribe<JointState>("joint_states", [this](const JointState& message) {
    Joints joints{};
    std::size_t found = 0;
    for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i)
      for (std::size_t j = 0; j < kJoints; ++j)
        if (message.name[i] == joints_.value()[j] && std::isfinite(message.position[i])) joints[j] = message.position[i], ++found;
    std::lock_guard<std::mutex> lock(mutex_);
    if (found == kJoints) measured_ = joints;
  });
  const auto hear = [this](Heard& heard) {
    return [this, &heard](const String& message) {
      std::lock_guard<std::mutex> lock(mutex_);
      heard = {message.data, now()};
    };
  };
  subscribe<String>(ARM_TORQUE_STATE_TOPIC_NAME, hear(own_arm_torque_), QOS_TORQUE_STATE);
  subscribe<String>(WHEEL_TORQUE_STATE_TOPIC_NAME, hear(own_wheel_torque_), QOS_TORQUE_STATE);
  create_timer(0.01, [this] { tick(); });
  publish_state();

  leader_strings_.push_back(leader.topics().subscribe<String>(ARM_TORQUE_STATE_TOPIC_NAME, hear(leader_arm_torque_), QOS_TORQUE_STATE));
  leader_strings_.push_back(leader.topics().subscribe<String>(WHEEL_TORQUE_STATE_TOPIC_NAME, hear(leader_wheel_torque_), QOS_TORQUE_STATE));
  leader_joints_ = leader.topics().subscribe<JointState>("joint_states", [this](const JointState& message) { on_leader_joint_states(message); }, srf_engine::QOS_COMMAND);
}

LeaderFollowerNode::~LeaderFollowerNode() {
  leader_joints_.cancel();
  for (auto& subscription : leader_strings_) subscription.cancel();
  shutdown();
}

void LeaderFollowerNode::on_leader_joint_states(const JointState& message) {
  Joints joints{};
  double left = NAN, right = NAN;
  std::size_t found = 0;
  for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i) {
    if (!std::isfinite(message.position[i])) continue;
    for (std::size_t j = 0; j < kJoints; ++j)
      if (message.name[i] == joints_.value()[j]) joints[j] = message.position[i], ++found;
    if (i < message.velocity.size()) {
      if (message.name[i] == "wheel_left_joint") left = message.velocity[i];
      if (message.name[i] == "wheel_right_joint") right = message.velocity[i];
    }
  }
  if (found != kJoints || !std::isfinite(left) || !std::isfinite(right)) return;  // 덜 온 값은 안 온 것으로 친다 → leader_timeout 뒤에 선다
  {
    std::lock_guard<std::mutex> lock(mutex_);
    leader_ = joints;
    leader_linear_ = wheel_radius_.value() * (left + right) / 2.0;
    leader_angular_ = wheel_radius_.value() * (right - left) / wheel_separation_.value();
    leader_time_ = now();
  }
  publish("leader/joint_states", message);
}

std::string LeaderFollowerNode::trouble(const Heard& torque, const char* what) const {
  const double oldest = now() - leader_timeout_.value();
  if (leader_time_ < oldest) return "리더의 joint_states 가 오지 않는다";
  if (torque.time < oldest || (torque.text != "on" && torque.text != "off"))
    return std::string("리더의 ") + what + " 토크 상태를 모른다 (리더에서 set_torque 를 한 번 부른다)";
  if (torque.text == "on") return std::string("리더의 ") + what + " 토크가 켜져 있다 — 사람이 움직일 수 없다 (리더에서 set_torque false)";
  return {};
}

SetBoolResponse LeaderFollowerNode::enable_arm(bool on) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!on) {
    arm_ = Arm::Off, arm_reason_.clear();
    publish_state();
    return {true, "팔 따라가기 꺼짐 (토크는 그대로 — 팔은 그 자리를 지킨다)"};
  }
  if (arm_ != Arm::Off) return {true, "이미 켜져 있다"};
  std::string why = trouble(leader_arm_torque_, "팔");
  if (why.empty() && own_arm_torque_.text == "off") why = "이 로봇의 팔 토크가 꺼져 있다 (arm/set_torque true)";
  if (why.empty() && !measured_) why = "이 로봇의 joint_states 가 아직 없다";
  if (!why.empty()) return {false, why};
  command_ = *measured_;
  if (gripper_command_) command_[kGripper] = *gripper_command_;
  arm_ = Arm::Align, arm_reason_.clear();
  publish_state();
  return {true, "팔 따라가기 켜짐 — 리더 자세로 천천히 맞춘 뒤 1:1 로 따라간다"};
}

SetBoolResponse LeaderFollowerNode::enable_base(bool on) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!on) {
    if (base_on_) stop_base("");
    return {true, "바퀴 따라가기 꺼짐"};
  }
  if (base_on_) return {true, "이미 켜져 있다"};
  std::string why = trouble(leader_wheel_torque_, "바퀴");
  if (why.empty() && own_wheel_torque_.text == "off") why = "이 로봇의 바퀴 토크가 꺼져 있다 (wheel/set_torque true)";
  if (!why.empty()) return {false, why};
  base_on_ = true, linear_ = angular_ = 0.0, base_reason_.clear();
  publish_state();
  return {true, "바퀴 따라가기 켜짐"};
}

void LeaderFollowerNode::tick() {
  std::lock_guard<std::mutex> lock(mutex_);
  const double current = now();
  const double dt = last_tick_ < 0.0 ? 0.0 : std::clamp(current - last_tick_, 0.0, 0.05);
  last_tick_ = current;
  if (arm_ != Arm::Off) tick_arm(dt);
  if (base_on_) tick_base(dt);
  publish_state();
}

void LeaderFollowerNode::tick_arm(double dt) {
  if (own_arm_torque_.text == "off") {  // 힘이 빠진 팔에 명령을 쌓아 두면 토크를 켤 때 그리로 튄다
    arm_ = Arm::Off, arm_reason_ = "이 로봇의 팔 토크가 꺼졌다";
    return;
  }
  arm_reason_ = trouble(leader_arm_torque_, "팔");
  if (!arm_reason_.empty()) {
    arm_ = Arm::Hold;
    return;
  }
  if (arm_ == Arm::Hold) arm_ = Arm::Align;
  const bool align = arm_ == Arm::Align;
  const auto lower = lower_limits_.value(), upper = upper_limits_.value();
  JointState message;
  message.header.stamp = now();
  bool there = measured_.has_value();
  for (std::size_t i = 0; i < kJoints; ++i) {
    const bool gripper = i == kGripper;
    double wanted = leader_[i];
    // OpenCR 은 다 닫힌 그리퍼를 0 으로 읽는데 관절의 닫힌 끝은 -0.010 이다: 0 에 가까울수록 끝까지 닫으라고 해야 얇은 물체도 조인다
    if (gripper && wanted < gripper_closing_.value()) wanted = lower[i] + std::max(0.0, wanted) / gripper_closing_.value() * (gripper_closing_.value() - lower[i]);
    const double target = std::max(lower[i], std::min(wanted, upper[i]));
    const double speed = gripper ? (align ? align_gripper_speed_ : max_gripper_speed_).value() : (align ? align_speed_ : max_joint_speed_).value();
    command_[i] = toward(command_[i], target, speed * dt);
    there = there && command_[i] == target && (gripper || std::abs((*measured_)[i] - target) <= align_tolerance_.value());  // 그리퍼는 물건을 쥐면 못 따라온다
    message.name.push_back(joints_.value()[i]);
    message.position.push_back(command_[i]);
  }
  gripper_command_ = command_[kGripper];
  if (align && there) arm_ = Arm::Follow;
  publish(kCommandTopic, message, srf_engine::QOS_COMMAND);
}

void LeaderFollowerNode::tick_base(double dt) {
  std::string why = trouble(leader_wheel_torque_, "바퀴");
  if (why.empty() && own_wheel_torque_.text == "off") why = "이 로봇의 바퀴 토크가 꺼졌다";
  if (!why.empty()) {
    stop_base(why);
    return;
  }
  const auto wanted = [](double value, double deadband, double limit) { return std::abs(value) < deadband ? 0.0 : std::clamp(value, -limit, limit); };
  linear_ = toward(linear_, wanted(leader_linear_, linear_deadband_.value(), max_linear_speed_.value()), max_linear_accel_.value() * dt);
  angular_ = toward(angular_, wanted(leader_angular_, angular_deadband_.value(), max_angular_speed_.value()), max_angular_accel_.value() * dt);
  srf_engine::msgs::Twist twist;
  twist.linear.x = linear_;
  twist.angular.z = angular_;
  publish(kBaseTopic, twist, srf_engine::QOS_CMD_VEL);
}

void LeaderFollowerNode::stop_base(const std::string& reason) {
  base_on_ = false, linear_ = angular_ = 0.0, base_reason_ = reason;
  publish(kBaseTopic, srf_engine::msgs::Twist{}, srf_engine::QOS_CMD_VEL);  // 가속 한계 없이 바로 0
  if (!reason.empty()) logger().warn("바퀴 따라가기를 멈췄다: %s — 다시 켜야 간다", reason.c_str());
  publish_state();
}

void LeaderFollowerNode::publish_state() {
  static constexpr const char* kNames[] = {"off", "align", "follow", "hold"};
  srf_engine::Json state = srf_engine::Json::object();
  state["arm"] = kNames[static_cast<int>(arm_)];
  state["arm_reason"] = arm_reason_;
  state["base"] = base_on_ ? "on" : "off";
  state["base_reason"] = base_reason_;
  const std::string text = state.dump();
  if (text == last_state_) return;
  last_state_ = text;
  publish(kStateTopic, String{text}, srf_engine::QOS_LATCHED);
}

}  // namespace physical_ai
