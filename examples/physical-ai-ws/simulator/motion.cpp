#include "motion.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "srf/bag/mcap.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/net/topic_codec.hpp"

namespace physical_ai::sim {

using srf_engine::msgs::JointState;
using srf_engine::msgs::Pose2D;
using srf_engine::msgs::Twist;

namespace {
constexpr const char* kArmJoints[] = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
constexpr double kTurn = 2.0 * 3.14159265358979323846;

class Script {
 public:
  Commands out;
  double t = 0.0;
  Joints arm{0.0, -1.05, 0.35, 0.70, 0.010};  // ROBOTIS home

  void hold(double seconds) { t += seconds; }
  void go(const Joints& to, double seconds) { arm = to, out.arm.emplace_back(t, arm_command(arm)), hold(seconds); }
  void step(std::size_t joint, double by, double seconds) {
    auto to = arm;
    to[joint] += by;
    go(to, seconds);
  }
  void sine(std::size_t joint, double amplitude, double period, double cycles) {
    const Joints center = arm;
    const double begin = t;
    for (; t < begin + period * cycles; t += 0.02) {
      arm[joint] = center[joint] + amplitude * std::sin(kTurn * (t - begin) / period);
      out.arm.emplace_back(t, arm_command(arm));
    }
    go(center, 0.5);
  }
  void drop(double seconds, double after) {
    out.torque.emplace_back(t, false), hold(seconds);
    out.torque.emplace_back(t, true), hold(after);
  }
  template <class Speed>
  void drive(double seconds, Speed speed) {
    const double begin = t;
    for (; t < begin + seconds; t += 0.05) {
      Twist twist;
      const auto [v, w] = speed(t - begin);
      twist.linear.x = v, twist.angular.z = w;
      out.base.emplace_back(t, twist);
    }
  }
  void drive(double v, double w, double seconds) {
    drive(seconds, [=](double) { return std::pair{v, w}; });
    drive(0.6, [](double) { return std::pair{0.0, 0.0}; });  // 서기
  }
};
}  // namespace

JointState arm_command(const Joints& joints) {
  JointState out;
  for (std::size_t i = 0; i < 5; ++i) out.name.push_back(kArmJoints[i]), out.position.push_back(joints[i]);
  return out;
}

double value_of(const JointState& state, const std::string& name, const std::vector<double>& values) {
  const auto at = std::find(state.name.begin(), state.name.end(), name);
  const auto i = static_cast<std::size_t>(at - state.name.begin());
  return at != state.name.end() && i < values.size() ? values[i] : NAN;
}

Track<JointState> fresh(const Track<JointState>& joints, double period) {
  Track<JointState> out;
  const JointState* last = nullptr;
  for (const auto& [time, state] : joints) {
    bool changed = false;
    if (last != nullptr)
      for (const char* name : {"joint1", "joint2", "joint3", "joint4"})
        changed = changed || value_of(state, name, state.position) != value_of(*last, name, last->position) || value_of(state, name, state.velocity) != value_of(*last, name, last->velocity) ||
                  value_of(state, name, state.effort) != value_of(*last, name, last->effort);
    if (changed || out.empty() || time - out.back().first >= period - 1e-3) out.emplace_back(time, state);
    last = &state;
  }
  return out;
}

double Commands::end() const {
  double end = 0.0;
  if (!arm.empty()) end = std::max(end, arm.back().first);
  if (!base.empty()) end = std::max(end, base.back().first);
  if (!torque.empty()) end = std::max(end, torque.back().first);
  return end;
}

Commands motion(const std::string& name) {
  Script s;
  s.hold(1.0);
  s.go(s.arm, 2.5);
  const Joints home = s.arm;
  if (name == "arm") {
    // 머무는 시간을 조금씩 다르게: 명령이 나가는 박자 (20 Hz) 와 겹치는 자리가 골고루
    const double reach[] = {0.5, 0.35, 0.35, 0.4};
    for (std::size_t j = 0; j < 4; ++j) {
      s.step(j, reach[j], 1.23), s.step(j, -2.0 * reach[j], 1.56), s.step(j, reach[j], 1.11);
      s.sine(j, 0.3, 2.5, 2.0);
      s.sine(j, 0.12, 6.0, 1.0);  // 아주 느리게: 마찰이 보인다
    }
    for (const Joints& pose : {Joints{0.0, 0.0, 0.0, 0.0, 0.01}, Joints{0.0, 0.6, -0.3, 0.0, 0.01}, Joints{0.0, -0.5, 0.9, 0.0, 0.01}, Joints{0.0, 0.3, 0.3, 0.8, 0.01}}) s.go(pose, 2.17);
    s.go({0.0, 0.2, -0.2, 0.3, 0.01}, 1.6), s.drop(0.35, 1.0);
    s.go({0.0, -0.5, 0.3, 0.5, 0.01}, 1.6), s.drop(0.35, 1.0);
    s.go({0.6, 0.0, -0.4, 0.9, 0.01}, 1.8), s.drop(0.35, 1.0);
    s.go(home, 1.5);
    for (const double jaw : {0.019, 0.0, 0.019, 0.010}) s.step(4, jaw - s.arm[4], 1.13);
  } else if (name == "base") {
    for (const double v : {0.05, 0.10, 0.20}) s.drive(v, 0.0, 2.5), s.drive(-v, 0.0, 2.5);
    for (const double w : {0.5, 1.0}) s.drive(0.0, w, 4.0), s.drive(0.0, -w, 4.0);
    s.drive(0.15, 0.0, 5.0), s.drive(-0.15, 0.0, 5.0);
    s.drive(0.0, 0.8, 7.85), s.drive(0.0, -0.8, 7.85);  // 한 바퀴씩
  } else if (name == "curve") {
    s.drive(16.0, [](double t) { return std::pair{0.10, 0.6 * std::sin(kTurn * t / 8.0)}; });
    s.drive(0.0, 0.0, 0.5);
  } else {
    throw std::runtime_error("모르는 동작: " + name);
  }
  return s.out;
}

Recording read_recording(const std::string& path) {
  Recording out;
  srf::bag::Reader reader(path);
  srf::bag::Message message;
  while (reader.next(message)) {
    const std::string& topic = message.channel->topic;
    const double time = static_cast<double>(message.log_time) * 1e-9;
    const auto take = [&](auto& track) {
      using T = typename std::decay_t<decltype(track)>::value_type::second_type;
      const auto* codec = srf_engine::net::find_topic_type(message.channel->type);
      if (codec == nullptr || message.channel->type != srf_engine::msgs::message_type_name<T>()) throw std::runtime_error(topic + ": 형식이 " + message.channel->type + " 다");
      if (const auto decoded = codec->decode(message.data.data(), message.data.size())) track.emplace_back(time, *static_cast<const T*>(decoded.get()));
    };
    if (topic == "joint_states") take(out.joints);
    else if (topic == "arm_joint_command") take(out.commands.arm);
    else if (topic == "cmd_vel") take(out.commands.base);
    else if (topic == "odom") take(out.odom);
    else if (topic == "scan") take(out.scans);
    else if (topic == "arm/torque_state") {
      Track<srf_engine::msgs::String> state;
      take(state);
      auto& torque = out.commands.torque;
      if (!state.empty() && state[0].second.data != "unknown") {
        const bool on = state[0].second.data == "on";
        if (torque.empty() ? !on : torque.back().second != on) torque.emplace_back(time, on);  // 바뀐 때만
      }
    } else if (topic == "tf_static") {
      Track<srf_engine::msgs::TFMessage> fixed;
      take(fixed);
      for (const auto& [at, tf] : fixed)
        for (const auto& t : tf.transforms)
          if (t.header.frame_id == "map" && t.child_frame_id == "odom") out.start = Pose2D{t.transform.translation.x, t.transform.translation.y, srf_engine::math::yaw_of(t.transform.rotation)};
    }
  }
  if (out.joints.empty()) throw std::runtime_error(path + ": joint_states 가 없다");
  if (out.commands.arm.empty() && out.commands.base.empty()) throw std::runtime_error(path + ": 명령 (arm_joint_command · cmd_vel) 이 없다");
  const auto sort = [](auto& track) { std::stable_sort(track.begin(), track.end(), [](const auto& a, const auto& b) { return a.first < b.first; }); };
  sort(out.joints), sort(out.commands.arm), sort(out.commands.base), sort(out.odom), sort(out.scans);
  return out;
}

void Player::play(double t) {
  t += 1e-6;
  for (; torque_ < commands_.torque.size() && commands_.torque[torque_].first <= t; ++torque_)
    context_.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("arm/set_torque", {commands_.torque[torque_].second});
  for (; arm_ < commands_.arm.size() && commands_.arm[arm_].first <= t; ++arm_) context_.topics().publish("arm_joint_command", commands_.arm[arm_].second, srf_engine::QOS_COMMAND);
  for (; base_ < commands_.base.size() && commands_.base[base_].first <= t; ++base_) context_.topics().publish("cmd_vel", commands_.base[base_].second, srf_engine::QOS_CMD_VEL);
}

}  // namespace physical_ai::sim
