#include "replay.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "srf/bag/mcap.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/net/topic_codec.hpp"

namespace physical_ai::sim {

using srf_engine::msgs::JointState;
using srf_engine::msgs::Odometry;
using srf_engine::msgs::Pose2D;
using srf_engine::msgs::TFMessage;
using srf_engine::msgs::Twist;

namespace {
template <class T>
using Track = std::vector<std::pair<double, T>>;  // (시각, 메시지), 시각 차례

struct Recording {
  Track<JointState> joints, arm;
  Track<Twist> base;
  Track<Odometry> odom;
  std::optional<Pose2D> start;  // map → odom (있으면 그 자리에서 되튼다)
};

Recording read(const std::string& path) {
  Recording out;
  srf::bag::Reader reader(path);
  srf::bag::Message message;
  while (reader.next(message)) {
    const std::string& topic = message.channel->topic;
    const auto take = [&](auto& track) {
      using T = typename std::decay_t<decltype(track)>::value_type::second_type;
      const auto* codec = srf_engine::net::find_topic_type(message.channel->type);
      if (codec == nullptr || message.channel->type != srf_engine::msgs::message_type_name<T>()) throw std::runtime_error(topic + ": 형식이 " + message.channel->type + " 다");
      if (const auto decoded = codec->decode(message.data.data(), message.data.size())) track.emplace_back(static_cast<double>(message.log_time) * 1e-9, *static_cast<const T*>(decoded.get()));
    };
    if (topic == "joint_states") take(out.joints);
    else if (topic == "arm_joint_command") take(out.arm);
    else if (topic == "cmd_vel") take(out.base);
    else if (topic == "odom") take(out.odom);
    else if (topic == "tf_static") {
      Track<TFMessage> fixed;
      take(fixed);
      for (const auto& [time, tf] : fixed)
        for (const auto& t : tf.transforms)
          if (t.header.frame_id == "map" && t.child_frame_id == "odom") out.start = Pose2D{t.transform.translation.x, t.transform.translation.y, srf_engine::math::yaw_of(t.transform.rotation)};
    }
  }
  if (out.joints.empty()) throw std::runtime_error(path + ": joint_states 가 없다");
  if (out.arm.empty() && out.base.empty()) throw std::runtime_error(path + ": 팔로워 명령 (arm_joint_command · cmd_vel) 이 없다");
  const auto sort = [](auto& track) { std::stable_sort(track.begin(), track.end(), [](const auto& a, const auto& b) { return a.first < b.first; }); };
  sort(out.joints), sort(out.arm), sort(out.base), sort(out.odom);
  return out;
}

double value_of(const JointState& state, const std::string& name, const std::vector<double>& values) {
  const auto at = std::find(state.name.begin(), state.name.end(), name);
  const auto i = static_cast<std::size_t>(at - state.name.begin());
  return at != state.name.end() && i < values.size() ? values[i] : NAN;
}

// 시각 t 의 값 (앞뒤 메시지 사이를 잇는다)
double sample(const Track<JointState>& track, double t, const std::string& name, bool velocity) {
  const auto after = std::lower_bound(track.begin(), track.end(), t, [](const auto& item, double time) { return item.first < time; });
  if (after == track.end() || (after == track.begin() && after->first > t)) return NAN;
  const auto read = [&](const JointState& s) { return value_of(s, name, velocity ? s.velocity : s.position); };
  if (after == track.begin()) return read(after->second);
  const auto before = std::prev(after);
  const double k = (t - before->first) / std::max(1e-9, after->first - before->first);
  return read(before->second) * (1.0 - k) + read(after->second) * k;
}

Pose2D moved(const Track<Odometry>& odom) {
  if (odom.empty()) return {};
  const auto pose = [](const Odometry& o) { return Pose2D{o.pose.pose.position.x, o.pose.pose.position.y, srf_engine::math::yaw_of(o.pose.pose.orientation)}; };
  const Pose2D a = pose(odom.front().second), b = pose(odom.back().second);
  const double c = std::cos(a.theta), s = std::sin(a.theta), dx = b.x - a.x, dy = b.y - a.y;
  return {c * dx + s * dy, -s * dx + c * dy, std::remainder(b.theta - a.theta, 2.0 * 3.14159265358979323846)};
}
}  // namespace

ReplayReport replay(const std::string& bag, SimulationOptions options, double command_delay) {
  const Recording recording = read(bag);
  options.with_leader = false;
  options.record.clear();
  if (recording.start) options.follower_start = *recording.start;
  Simulation sim(options);
  auto& topics = sim.follower().app->context().topics();
  sim.run(0.5);
  sim.world().place_objects({0.05, 0.0, 0.0});
  // 녹화의 첫 자세로 간 뒤에 시작한다
  JointState first;
  for (const char* name : {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}) {
    first.name.push_back(name);
    first.position.push_back(value_of(recording.joints.front().second, name, recording.joints.front().second.position));
  }
  topics.publish("arm_joint_command", first, srf_engine::QOS_COMMAND);
  sim.run(4.0);

  Track<JointState> joints;
  Track<Odometry> odom;
  const double begin = recording.joints.front().first, offset = begin - sim.time();
  auto joint_subscription = topics.subscribe<JointState>("joint_states", [&](const JointState& m) { joints.emplace_back(sim.time() + offset, m); });
  auto odom_subscription = topics.subscribe<Odometry>("odom", [&](const Odometry& m) { odom.emplace_back(sim.time() + offset, m); });
  auto arm = recording.arm.begin();
  auto base = recording.base.begin();
  const double end = recording.joints.back().first;
  while (sim.time() + offset < end) {
    const double due = sim.time() + offset - command_delay;
    for (; arm != recording.arm.end() && arm->first <= due; ++arm) topics.publish("arm_joint_command", arm->second, srf_engine::QOS_COMMAND);
    for (; base != recording.base.end() && base->first <= due; ++base) topics.publish("cmd_vel", base->second, srf_engine::QOS_CMD_VEL);
    sim.step();
  }
  joint_subscription.cancel(), odom_subscription.cancel();

  ReplayReport report;
  report.seconds = end - begin;
  report.arm_commands = recording.arm.size(), report.base_commands = recording.base.size(), report.samples = recording.joints.size();
  const auto compare = [&](const std::string& name, bool velocity) {
    std::vector<double> errors;
    for (const auto& [time, state] : recording.joints) {
      const double error = sample(joints, time, name, velocity) - value_of(state, name, velocity ? state.velocity : state.position);
      if (std::isfinite(error)) errors.push_back(error);
    }
    return spread(std::move(errors));
  };
  for (const auto& name : first.name) report.position[name] = compare(name, false);
  for (const char* name : {"wheel_left_joint", "wheel_right_joint"}) report.wheel_velocity[name] = compare(name, true);
  report.recorded_moved = moved(recording.odom), report.simulated_moved = moved(odom);
  return report;
}

std::string ReplayReport::text() const {
  constexpr double kDegrees = 180.0 / 3.14159265358979323846;
  char line[256];
  std::snprintf(line, sizeof(line), "%.1f s · 팔 명령 %zu · 바퀴 명령 %zu · 견준 값 %zu\n", seconds, arm_commands, base_commands, samples);
  std::string out = line;
  for (const auto& [name, s] : position) {
    const bool gripper = name == "gripper_left_joint";
    const double unit = gripper ? 1e3 : kDegrees;
    std::snprintf(line, sizeof(line), "  %-19s 중앙 %6.2f · 95%% %6.2f · 최대 %6.2f %s\n", name.c_str(), s.median * unit, s.p95 * unit, s.max * unit, gripper ? "mm" : "°");
    out += line;
  }
  for (const auto& [name, s] : wheel_velocity) {
    std::snprintf(line, sizeof(line), "  %-19s 중앙 %6.3f · 95%% %6.3f · 최대 %6.3f rad/s\n", name.c_str(), s.median, s.p95, s.max);
    out += line;
  }
  std::snprintf(line, sizeof(line), "  간 자리 (odom)  녹화 x %.3f y %.3f m yaw %.2f° · 시뮬 x %.3f y %.3f m yaw %.2f°\n", recorded_moved.x, recorded_moved.y, recorded_moved.theta * kDegrees, simulated_moved.x,
                simulated_moved.y, simulated_moved.theta * kDegrees);
  return out + line;
}

}  // namespace physical_ai::sim
