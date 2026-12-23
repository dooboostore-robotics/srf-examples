// 채점: 진짜 역할의 녹화 + 숨긴 답 (--answers) 으로 복제가 얼마나 다르게 움직이는지. 맞추기 전 · 후 · 바닥 (숨긴 값 그대로)
//   physical_ai_twin_score --answers DIR --motion NAME --recording FILE.mcap [--found FILE.yaml] [--phase SEC]    한 줄에 하나씩 CSV 로 찍는다
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <fstream>
#include <string>

#include "fingertip.hpp"
#include "replay.hpp"
#include "scan_match.hpp"
#include "scene.hpp"
#include "srf_engine/util/args.hpp"

namespace {
using namespace physical_ai;
using srf_engine::msgs::Pose2D;

sim::Track<Pose2D> read_poses(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error(path + " 를 열지 못했다");
  sim::Track<Pose2D> out;
  std::string line;
  std::getline(file, line);
  while (std::getline(file, line)) {
    double t = 0, x = 0, y = 0, yaw = 0;
    if (std::sscanf(line.c_str(), "%lf,%lf,%lf,%lf", &t, &x, &y, &yaw) == 4) out.emplace_back(t, Pose2D{x, y, yaw});
  }
  return out;
}

int run(const srf_engine::Args& args) {
  const std::string answers = args.get("--answers", ""), name = args.get("--motion", ""), bag = args.get("--recording", ""), found = args.get("--found", "");
  const double phase = args.get("--phase", 0.0);
  if (args.help() || answers.empty() || name.empty() || bag.empty() || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: physical_ai_twin_score --answers DIR --motion NAME --recording FILE.mcap [--found FILE.yaml] [--phase SEC]\n");
    return args.help() ? 0 : 2;
  }
  const auto recording = sim::read_recording(bag);
  const auto truth = read_poses(answers + "/poses_" + name + ".csv");
  const auto readings = sim::fresh(recording.joints);
  const twin::Fingertip fingertip;
  const char* joints[] = {"joint1", "joint2", "joint3", "joint4"};

  std::vector<std::pair<const char*, sim::RobotPhysics>> rows{{"before", {}}};
  if (!found.empty()) rows.emplace_back("after", sim::RobotPhysics::load(found));
  rows.emplace_back("floor", sim::RobotPhysics::load(answers + "/physics.yaml"));
  for (const auto& [label, physics] : rows) {
    auto options = twin::scene(name);
    options.follower_physics = physics;
    options.noisy = false, options.lidar = false;
    options.status_period = 0.01;
    const auto twin = sim::respond(recording, options, phase);
    double sum = 0.0, worst = 0.0;
    int count = 0;
    std::vector<double> tip;
    for (const auto& [time, state] : readings) {
      std::array<double, 4> a{}, b{};
      bool ok = true;
      for (std::size_t i = 0; i < 4; ++i) {
        a[i] = sim::value_of(state, joints[i], state.position), b[i] = sim::sample(twin.joints, time, joints[i], false);
        ok = ok && std::isfinite(a[i] + b[i]);
      }
      if (!ok) continue;
      for (std::size_t i = 0; i < 4; ++i) sum += (a[i] - b[i]) * (a[i] - b[i]), worst = std::max(worst, std::abs(a[i] - b[i])), ++count;
      const auto p = fingertip.at(a), q = fingertip.at(b);
      tip.push_back(std::hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]));
    }
    const auto tips = sim::spread(std::move(tip));
    const auto real = sim::relative(truth.front().second, truth.back().second), copy = sim::relative(twin.body.front().second, twin.body.back().second);
    std::printf("%s,%s,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f\n", name.c_str(), label, std::sqrt(sum / count) / sim::kDeg, worst / sim::kDeg, tips.median * 1e3, tips.p95 * 1e3,
                std::hypot(real.x - copy.x, real.y - copy.y) * 1e3, std::abs(std::remainder(real.theta - copy.theta, 360.0 * sim::kDeg)) / sim::kDeg);
  }
  // 스캔으로 잰 몸 자리가 참 자세와 얼마나 다른가 (재는 도구 자체의 오차)
  std::vector<double> scan_error, scan_turn;
  for (const auto& [time, pose] : twin::scan_poses(recording.scans, srf_simulator::robots::robotis::TurtleBot3Manipulation::kLidarMountX)) {
    const auto at = std::lower_bound(truth.begin(), truth.end(), time - 1e-6, [](const auto& item, double t) { return item.first < t; });
    if (at == truth.end()) break;
    const auto real = sim::relative(truth.front().second, at->second);
    scan_error.push_back(std::hypot(real.x - pose.x, real.y - pose.y)), scan_turn.push_back(std::remainder(real.theta - pose.theta, 360.0 * sim::kDeg));
  }
  const auto e = sim::spread(scan_error), turn = sim::spread(scan_turn);
  std::printf("%s,scan,,,%.3f,%.3f,%.3f,%.3f\n", name.c_str(), e.median * 1e3, e.p95 * 1e3, e.max * 1e3, turn.p95 / sim::kDeg);
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    return run(srf_engine::Args(argc, argv));
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[score] %s\n", error.what());
    return 1;
  }
}
