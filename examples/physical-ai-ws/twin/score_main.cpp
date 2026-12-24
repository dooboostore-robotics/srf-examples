// 채점: 진짜 역할의 녹화 + 숨긴 답 (--answers) 으로 복제가 얼마나 다르게 움직이는지. 맞추기 전 · 후 · 바닥 (숨긴 값 그대로)
//   physical_ai_twin_score --answers DIR --motion NAME --recording FILE.mcap [--found FILE.yaml] [--phase SEC]    한 줄에 하나씩 CSV 로 찍는다
#include <cstdio>
#include <exception>
#include <fstream>
#include <string>

#include "replay.hpp"
#include "robot_cfg.hpp"
#include "scene.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_twin/calibration/score.hpp"

namespace {
using namespace physical_ai;
using srf_engine::msgs::Pose2D;

srf_twin::Track<Pose2D> read_poses(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error(path + " 를 열지 못했다");
  srf_twin::Track<Pose2D> out;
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
  const auto readings = srf_twin::fresh(recording.joints, twin::kArmJoints, twin::kReadingPeriod);
  const auto fingertip = twin::fingertip();

  std::vector<std::pair<const char*, sim::RobotPhysics>> rows{{"before", {}}};
  if (!found.empty()) rows.emplace_back("after", sim::RobotPhysics::load(found));
  rows.emplace_back("floor", sim::RobotPhysics::load(answers + "/physics.yaml"));
  for (const auto& [label, physics] : rows) {
    auto options = twin::scene(name);
    options.follower_physics = physics;
    options.noisy = false, options.lidar = false;
    options.status_period = 0.01;
    const auto s = srf_twin::score(readings, truth, sim::respond(recording, options, phase), twin::kArmJoints, fingertip);
    std::printf("%s,%s,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f\n", name.c_str(), label, s.joint_rms / sim::kDeg, s.joint_worst / sim::kDeg, s.tip.median * 1e3, s.tip.p95 * 1e3, s.body * 1e3, s.yaw / sim::kDeg);
  }
  // 스캔으로 잰 몸 자리가 참 자세와 얼마나 다른가 (재는 도구 자체의 오차)
  const auto [position, yaw] = srf_twin::scan_score(srf_twin::scan_poses(recording.scans, twin::kLidar), truth);
  std::printf("%s,scan,,,%.3f,%.3f,%.3f,%.3f\n", name.c_str(), position.median * 1e3, position.p95 * 1e3, position.max * 1e3, yaw.p95 / sim::kDeg);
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
