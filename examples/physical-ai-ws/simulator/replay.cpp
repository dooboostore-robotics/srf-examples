#include "replay.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

#include "srf_engine/math.hpp"

namespace physical_ai::sim {

using srf_engine::msgs::JointState;
using srf_engine::msgs::Odometry;
using srf_engine::msgs::Pose2D;

namespace {
Pose2D moved(const Track<Odometry>& odom) {
  if (odom.empty()) return {};
  const auto pose = [](const Odometry& o) { return Pose2D{o.pose.pose.position.x, o.pose.pose.position.y, srf_engine::math::yaw_of(o.pose.pose.orientation)}; };
  return relative(pose(odom.front().second), pose(odom.back().second));
}
}  // namespace

double sample(const Track<JointState>& track, double t, const std::string& name, bool velocity) {
  const auto after = std::lower_bound(track.begin(), track.end(), t, [](const auto& item, double time) { return item.first < time; });
  if (after == track.end() || (after == track.begin() && after->first > t)) return NAN;
  const auto read = [&](const JointState& s) { return value_of(s, name, velocity ? s.velocity : s.position); };
  if (after == track.begin()) return read(after->second);
  const auto before = std::prev(after);
  const double k = (t - before->first) / std::max(1e-9, after->first - before->first);
  return read(before->second) * (1.0 - k) + read(after->second) * k;
}

Response respond(const Recording& recording, SimulationOptions options, double phase) {
  options.with_leader = false;
  options.record.clear();
  if (recording.start) options.follower_start = *recording.start;
  double shift = 0.0;
  if (options.follower_physics) {  // 녹화로는 명령 + 상태 늦음의 합만 안다: 걸음 (10 ms) 으로 떨어지는 몫은 명령에, 나머지는 잰 시각에
    auto& p = *options.follower_physics;
    const double total = p[kCommandDelay] + p[kStatusDelay];
    p[kCommandDelay] = std::floor(total / 0.01 + 1e-6) * 0.01, p[kStatusDelay] = 0.0;
    shift = total - p[kCommandDelay];
  }
  Simulation sim(options);
  auto& context = sim.follower().app->context();
  sim.run(0.5);
  sim.world().place_objects(options.object);
  // 녹화의 첫 자세로 간 뒤에 시작한다
  Joints first{};
  const char* names[] = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  for (std::size_t i = 0; i < 5; ++i) first[i] = value_of(recording.joints.front().second, names[i], recording.joints.front().second.position);
  context.topics().publish("arm_joint_command", arm_command(first), srf_engine::QOS_COMMAND);
  sim.run(4.0 + phase);

  Response out;
  const double begin = recording.joints.front().first, offset = begin - sim.time();
  auto joints = context.topics().subscribe<JointState>("joint_states", [&](const JointState& m) { out.joints.emplace_back(sim.time() + offset + shift, m); });
  auto odom = context.topics().subscribe<Odometry>("odom", [&](const Odometry& m) { out.odom.emplace_back(sim.time() + offset, m); });
  Player player(recording.commands, context);
  const double end = recording.joints.back().first;
  while (sim.time() + offset < end) {
    player.play(sim.time() + offset);
    sim.step();
    out.body.emplace_back(sim.time() + offset, sim.follower().body->pose);
  }
  joints.cancel(), odom.cancel();
  return out;
}

ReplayReport replay(const std::string& bag, SimulationOptions options, double command_delay) {
  auto recording = read_recording(bag);
  for (auto& [time, command] : recording.commands.arm) time += command_delay;
  for (auto& [time, command] : recording.commands.base) time += command_delay;
  for (auto& [time, command] : recording.commands.torque) time += command_delay;
  const auto twin = respond(recording, std::move(options));

  ReplayReport report;
  report.seconds = recording.joints.back().first - recording.joints.front().first;
  report.arm_commands = recording.commands.arm.size(), report.base_commands = recording.commands.base.size(), report.samples = recording.joints.size();
  const auto compare = [&](const std::string& name, bool velocity) {
    std::vector<double> errors;
    for (const auto& [time, state] : recording.joints) {
      const double error = sample(twin.joints, time, name, velocity) - value_of(state, name, velocity ? state.velocity : state.position);
      if (std::isfinite(error)) errors.push_back(error);
    }
    return spread(std::move(errors));
  };
  for (const char* name : {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}) report.position[name] = compare(name, false);
  for (const char* name : {"wheel_left_joint", "wheel_right_joint"}) report.wheel_velocity[name] = compare(name, true);
  report.recorded_moved = moved(recording.odom), report.simulated_moved = moved(twin.odom);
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
