#include "engine/nodes/poses/poses_node.hpp"

#include <array>
#include <set>
#include <utility>

#include "engine/walk/leg.hpp"
#include "opencr_srf/buzzer.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"

namespace chameleon {

namespace {
using srf_engine::msgs::String, srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse;
constexpr double kLevel = 0.1235;  // m: the height it walks at
bool moves(const srf_engine::msgs::Twist& twist) { return twist.linear.x != 0.0 || twist.linear.y != 0.0 || twist.angular.z != 0.0; }
}  // namespace

// The walk controller goes there at 10 cm/s and 34 deg/s at most, and only as far as all four legs reach
const std::map<std::string, Show>& PosesNode::poses() {
  static const auto all = [] {
    std::map<std::string, Show> poses{
        {"level", {{{0.0, kLevel, 0.0, 0.0, 0.0}}}},
        {"tall", {{{0.0, 0.19, 0.0, 0.0, 0.0}}}},
        {"low", {{{0.0, 0.07, 0.0, 0.0, 0.0}}}},
        {"bow", {{{0.0, kLevel, 0.0, 0.24, 0.0}}}},
        {"look_up", {{{0.0, kLevel, 0.0, -0.24, 0.0}}}},
        {"lean_left", {{{0.0, kLevel, -0.22, 0.0, 0.0}}}},
        {"lean_right", {{{0.0, kLevel, 0.22, 0.0, 0.0}}}},
        {"twist_left", {{{0.0, kLevel, 0.0, 0.0, 0.40}}}},
        {"twist_right", {{{0.0, kLevel, 0.0, 0.0, -0.40}}}},
        {"push_ups", {{{1.2, 0.07, 0.0, 0.0, 0.0}, {1.4, 0.135, 0.0, 0.0, 0.0}, {1.4, 0.07, 0.0, 0.0, 0.0}, {1.4, 0.135, 0.0, 0.0, 0.0}, {1.4, 0.07, 0.0, 0.0, 0.0}, {0.0, kLevel, 0.0, 0.0, 0.0}}}},
        {"shake", {{{0.9, kLevel, 0.0, 0.0, 0.25}, {1.7, kLevel, 0.0, 0.0, -0.25}, {1.7, kLevel, 0.0, 0.0, 0.25}, {1.7, kLevel, 0.0, 0.0, -0.25}, {0.0, kLevel, 0.0, 0.0, 0.0}}}}};
    poses.insert(dances().begin(), dances().end());
    return poses;
  }();
  return all;
}

PosesNode::PosesNode(srf_engine::Context& context, std::string name) : Node(context, std::move(name)), arms_{Arm{*this, std::string("FL_trajectory_controller/") + srf_engine::msgs::control::FOLLOW_JOINT_TRAJECTORY_ACTION}, Arm{*this, std::string("FR_trajectory_controller/") + srf_engine::msgs::control::FOLLOW_JOINT_TRAJECTORY_ACTION}} {
  legs_subscription_ = subscribe<String>("legs_state", [this](const String& message) {
    const std::lock_guard<std::mutex> lock(mutex_);
    legs_ = message.data;
    if (part_ == Part::Steps && legs_ != "standing" && legs_ != "changing" && legs_ != "walking") show_ = nullptr;
  }, srf_engine::QOS_LATCHED);
  pick_subscription_ = subscribe<String>("pick_status", [this](const String& message) {
    const std::lock_guard<std::mutex> lock(mutex_);
    pick_ = message.data;
    if (std::set<std::string>{"look", "near", "aim", "pick"}.contains(pick_)) show_ = nullptr;
  }, srf_engine::QOS_LATCHED);
  const auto walks = [this](const srf_engine::msgs::Twist& message) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (moves(message) && part_ == Part::Steps) show_ = nullptr;
  };
  teleop_subscription_ = subscribe<srf_engine::msgs::Twist>("cmd_vel_teleop", walks, srf_engine::QOS_COMMAND);
  navigation_subscription_ = subscribe<srf_engine::msgs::Twist>("cmd_vel_nav", walks, srf_engine::QOS_COMMAND);
  pose_ = create_service<String, TriggerResponse>("pose", [this](const String& request) { return start(request.data); });
  create_timer(0.01, [this] { go_on(); });  // music: a note that is 20 ms late is heard
}

TriggerResponse PosesNode::start(const std::string& name) {
  const std::lock_guard<std::mutex> lock(mutex_);
  const auto found = poses().find(name);
  const bool arm = name == "wave" || name == "salute";
  if (found == poses().end() && !arm) return {false, "There is no pose \"" + name + "\""};
  if (std::set<std::string>{"look", "near", "aim", "pick", "stow"}.contains(pick_)) return {false, "It is busy with picking something up"};
  if (part_ == Part::Freeing || part_ == Part::Moving) return {false, "It still has an arm up"};
  const bool floor = !arm && found->second.arms != nullptr;
  if (legs_ == "lying" && name == "level") {
    part_ = Part::Steps, show_ = nullptr;
    return context().services().call<TriggerRequest, TriggerResponse>("stand", {});
  }
  if (legs_ == "lying" && !floor) return {false, "It lies on the floor: press Stand up"};
  if (legs_ != "standing" && legs_ != "lying" && (legs_ != "changing" || arm || floor)) return {false, legs_ == "arm" ? "It stands on three legs: press Stand up" : "Stand up first"};
  show_ = nullptr, part_ = Part::Steps, next_ = 0, walk_ = {}, next_note_ = {};
  if (arm || floor) {
    salutes_ = name == "salute";
    const auto answer = arm ? context().services().call<String, TriggerResponse>("arm", {salutes_ ? "FR" : "FL"}) : context().services().call<TriggerRequest, TriggerResponse>("lie", {});
    if (answer.success) part_ = arm ? Part::Freeing : Part::Lying, due_ = now() + 15.0, show_ = floor ? &found->second : nullptr;
    return answer;
  }
  show_ = &found->second, due_ = now(), note_due_ = {due_, due_};
  return {true, ""};
}

void PosesNode::go_on() {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (part_ == Part::Lying || part_ == Part::Floor) return floor_on(legs_);
  if (part_ != Part::Steps) return arm_on(legs_);
  if (show_ == nullptr) return;
  play();
  const auto& steps = show_->steps;
  if (now() < due_ || next_ == steps.size()) {
    if (moves(walk_)) publish("cmd_vel_show", walk_, srf_engine::QOS_COMMAND);
    if (next_ == steps.size() && next_note_[0] == show_->voices[0].size() && next_note_[1] == show_->voices[1].size()) show_ = nullptr;
    return;
  }
  const auto& step = steps[next_++];
  due_ += step.seconds;  // not now(): it stays in time with the music
  const bool walked = moves(walk_);
  walk_ = {};
  walk_.linear.x = step.ahead, walk_.linear.y = step.left, walk_.angular.z = step.turn * 4.0;  // m/s, rad/s: the walk controller makes its top speed of it
  if (walked || moves(walk_)) publish("cmd_vel_show", walk_, srf_engine::QOS_COMMAND);
  if (moves(walk_)) return;
  srf_engine::msgs::PoseStamped pose;
  pose.header = {now(), "base_footprint"}, pose.pose.position.z = step.height, pose.pose.orientation = srf_engine::math::from_rpy(step.roll, step.pitch, step.yaw);
  publish("body_pose", std::move(pose), srf_engine::QOS_COMMAND);
}

void PosesNode::play() {
  static constexpr std::array kBuzzers{"front/buzzer", "rear/buzzer"};
  for (std::size_t v = 0; v < 2; ++v) {
    const auto& notes = show_->voices[v];
    if (next_note_[v] == notes.size() || now() < note_due_[v]) continue;
    const auto& note = notes[next_note_[v]++];
    note_due_[v] += note.seconds;
    if (note.hertz > 0) context().services().call<opencr_srf::BuzzerRequest, opencr_srf::BuzzerResponse>(kBuzzers[v], {note.hertz, static_cast<int>(note.seconds * 900.0)});  // 900: a little gap, or two of the same are one
  }
}

// It lies down, the arms dance, it stands up
void PosesNode::floor_on(const std::string& legs) {
  if (part_ == Part::Lying) {
    if (now() > due_) part_ = Part::Steps, show_ = nullptr;  // somebody said "stand" or "sit"
    if (legs != "lying" || show_ == nullptr) return;
    part_ = Part::Floor, began_ = now(), note_due_ = {began_, began_};
  }
  const double time = now() - began_;
  if (legs != "lying" || time >= show_->seconds()) {
    part_ = Part::Steps, show_ = nullptr;
    if (legs == "lying") context().services().call<TriggerRequest, TriggerResponse>("stand", {});
    return;
  }
  play();
  const auto arms = show_->arms(time);
  srf_engine::msgs::JointState joints;
  joints.header.stamp = now();
  for (std::size_t leg = 0; leg < 4; ++leg)
    for (std::size_t i = 0; i < 5; ++i) joints.name.push_back(std::string(kLegs[leg]) + (i < 4 ? "_joint" + std::to_string(i + 1) : "_gripper_left_joint")), joints.position.push_back(arms[leg][i]);
  publish("arm_joint_command", std::move(joints), srf_engine::QOS_COMMAND);
}

// Wave: the front left leg up, from side to side, and the hand opens and closes. Salute: the front right leg, and the buzzers blow. Then it is a foot again
void PosesNode::arm_on(const std::string& legs) {
  if (part_ == Part::Freeing) {
    if (now() > due_) part_ = Part::Steps;  // somebody said "stand" or "sit"
    if (legs != "arm") return;
    Goal goal;
    for (const char* joint : {"_joint1", "_joint2", "_joint3", "_joint4", "_gripper_left_joint"}) goal.trajectory.joint_names.push_back((salutes_ ? "FR" : "FL") + std::string(joint));
    double at = 0.0;
    const auto to = [&](double seconds, const std::array<double, 5>& joints) { goal.trajectory.points.push_back({.positions = {joints.begin(), joints.end()}, .time_from_start = at += seconds}); };
    constexpr double kFold = -0.785;  // rad, joint1 of FL: straight out of its corner
    if (salutes_) {  // out to the side, and the hand back to the head
      to(1.5, {-kFold, -0.7, -0.9, -1.7, -0.010}), to(1.0, {0.3, 0.45, -0.94, -1.75, -0.010});
      to(4.5, {0.3, 0.45, -0.94, -1.75, -0.010}), to(0.6, {0.3, 0.0, -0.8, -0.4, -0.010}), to(0.8, {-kFold, 0.0, -0.8, -0.4, -0.010});
      show_ = &fanfare(), note_due_ = {now() + 2.5, now() + 2.5};
    } else {
      to(1.8, {kFold, -0.7, -0.9, -1.7, -0.010}), to(1.2, {kFold, 0.0, -0.8, -0.4, -0.010});
      for (int i = 0; i < 3; ++i) to(0.7, {kFold + 0.4, 0.0, -0.8, -0.4, 0.0175}), to(0.7, {kFold - 0.4, 0.0, -0.8, -0.4, -0.010});
      to(0.6, {kFold, 0.0, -0.8, -0.4, -0.010});
    }
    part_ = Part::Moving;  // first: when the goal cannot be sent, the next time it goes back on four legs
    moving_ = arms_[salutes_ ? 1 : 0].send_goal(goal);
    return;
  }
  const bool moving = moving_ && moving_->status() == srf_engine::GoalStatus::Accepted;
  if (show_ != nullptr) play();
  if (legs == "arm" && moving) return;
  if (moving) moving_->cancel();
  moving_.reset(), part_ = Part::Steps, show_ = nullptr;
  if (legs == "arm") context().services().call<TriggerRequest, TriggerResponse>("stand", {});
}

}  // namespace chameleon
