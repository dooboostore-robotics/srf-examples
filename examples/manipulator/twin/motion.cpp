#include "twin/motion.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "srf/bag/mcap.hpp"
#include "srf_engine/msgs/controller_manager_msgs.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "twin/physics.hpp"

namespace manipulator::twin {

using srf_engine::msgs::JointState;
using srf_twin::Commands;
using srf_twin::Recording;
using srf_twin::Track;

namespace {
using Joints = std::array<double, 5>;  // joint1 … joint4 (rad) · 그리퍼 (m)
constexpr const char* kNames[] = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
constexpr double kTurn = 2.0 * 3.14159265358979323846;

JointState command(const Joints& joints) {
  JointState out;
  for (std::size_t i = 0; i < joints.size(); ++i) out.name.push_back(kNames[i]), out.position.push_back(joints[i]);
  return out;
}

class Script {
 public:
  Commands out;
  double t = 1.0;
  Joints arm{0.0, -1.0, 0.7, 0.3, 0.010};  // 앱의 home

  void go(const Joints& to, double seconds) { arm = to, out.arm.emplace_back(t, command(arm)), t += seconds; }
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
      out.arm.emplace_back(t, command(arm));
    }
    go(center, 0.5);
  }
  void drop(double seconds, double after) {
    out.torque.emplace_back(t, false), t += seconds;
    out.torque.emplace_back(t, true), t += after;
  }
};
}  // namespace

Commands motion(const std::string& name) {
  Script s;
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
  } else if (name == "check") {
    const double begin = s.t;
    for (; s.t < begin + 12.0; s.t += 0.02) {  // 네 관절이 저마다의 박자로
      const double u = s.t - begin, in = std::min(1.0, u / 2.0);
      s.arm = {0.7 * in * std::sin(kTurn * u / 7.0), -0.5 - 0.5 * std::cos(kTurn * u / 6.0) * in - 0.5 * (1.0 - in), 0.5 + 0.2 * (1.0 - in) + 0.3 * in * std::sin(kTurn * u / 4.0), 0.3 + 0.4 * in * std::sin(kTurn * u / 3.0), 0.01};
      s.out.arm.emplace_back(s.t, command(s.arm));
    }
    for (const Joints& pose : {Joints{0.8, 0.3, 0.0, 0.6, 0.01}, Joints{-0.6, -0.2, 0.6, 0.2, 0.01}, Joints{0.2, 0.5, -0.4, 0.9, 0.01}, home}) s.go(pose, 2.0);
  } else {
    throw std::runtime_error("모르는 동작: " + name + " (arm · check)");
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
    else if (topic == "arm/torque_state") {
      Track<srf_engine::msgs::String> state;
      take(state);
      auto& torque = out.commands.torque;
      if (!state.empty() && state[0].second.data != "unknown") {
        const bool on = state[0].second.data == "on";
        if (torque.empty() ? !on : torque.back().second != on) torque.emplace_back(time, on);  // 바뀐 때만
      }
    }
  }
  if (out.joints.empty()) throw std::runtime_error(path + ": joint_states 가 없다");
  if (out.commands.arm.empty()) throw std::runtime_error(path + ": 팔 명령 (arm_joint_command) 이 없다");
  const auto sort = [](auto& track) { std::stable_sort(track.begin(), track.end(), [](const auto& a, const auto& b) { return a.first < b.first; }); };
  sort(out.joints), sort(out.commands.arm);
  return out;
}

void settle(sim::Simulation& simulation, const JointState& first, double seconds) {
  using namespace srf_engine::msgs::controller_manager_msgs;
  auto& context = simulation.app().context();
  const auto run = [&](double s) { for (const double end = simulation.world().time() + s; simulation.world().time() < end - 1e-6;) simulation.step(); };
  run(0.5);
  SwitchControllerRequest request;
  request.start_controllers = {"arm_command_controller"}, request.stop_controllers = {"joint_trajectory_controller"}, request.strictness = 1;
  if (!context.services().call<SwitchControllerRequest, SwitchControllerResponse>("controller_manager/switch_controller", request).ok) throw std::runtime_error("arm_command_controller 를 켜지 못했다");
  Joints to{};
  for (std::size_t i = 0; i < to.size(); ++i) to[i] = srf_twin::value_of(first, kNames[i], first.position);
  context.topics().publish("arm_joint_command", command(to), srf_engine::QOS_COMMAND);
  run(seconds);
}

void Player::play(double t) {
  t += 1e-6;
  for (; torque_ < commands_.torque.size() && commands_.torque[torque_].first <= t; ++torque_)
    context_.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("arm/set_torque", {commands_.torque[torque_].second});
  for (; arm_ < commands_.arm.size() && commands_.arm[arm_].first <= t; ++arm_) context_.topics().publish("arm_joint_command", commands_.arm[arm_].second, srf_engine::QOS_COMMAND);
}

srf_twin::Response respond(const Recording& recording, const std::string& config, const std::vector<double>& values, const std::string& urdf, double phase) {
  // 녹화로는 명령 + 상태 늦음의 합만 안다: 걸음 (10 ms) 으로 떨어지는 몫은 명령에, 나머지는 잰 시각에
  auto physics = values;
  const double total = physics[kCommandDelay] + physics[kStatusDelay];
  physics[kCommandDelay] = std::floor(total / 0.01 + 1e-6) * 0.01, physics[kStatusDelay] = 0.0;
  const double shift = total - physics[kCommandDelay];

  sim::SimulationOptions options;
  options.config = config, options.camera = false, options.noisy = false;
  options.physics = to_config(physics, urdf);
  sim::Simulation simulation(options);
  auto& context = simulation.app().context();
  context.parameters().set("opencr", "control_read_period", 0.01);
  simulation.start_quiet();
  settle(simulation, recording.joints.front().second, 4.0 + phase);

  srf_twin::Response out;
  const double begin = recording.joints.front().first, end = recording.joints.back().first, offset = begin - simulation.world().time();
  auto joints = context.topics().subscribe<JointState>("joint_states", [&](const JointState& m) { out.joints.emplace_back(simulation.world().time() + offset + shift, m); });
  Player player(recording.commands, context);
  while (simulation.world().time() + offset < end) player.play(simulation.world().time() + offset), simulation.step();
  joints.cancel();
  out.body = {{begin, {}}, {end, {}}};  // 붙박이다
  return out;
}

}  // namespace manipulator::twin
