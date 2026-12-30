// 채점: 맞추기에 안 쓴 동작 (check) 의 녹화로 복제가 진짜와 얼마나 다르게 움직이는지. 맞추기 전 · 후 · 바닥 (숨긴 값 그대로)
//   twin_score --config configs/app.yaml --recording FILE.mcap --found FILE.yaml [--answers DIR]
#include <algorithm>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "engine/app.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_twin/calibration/score.hpp"
#include "twin/motion.hpp"
#include "twin/physics.hpp"

namespace {
using namespace manipulator;

int run(const srf_engine::Args& args) {
  const std::string config = args.get("--config", ""), bag = args.get("--recording", ""), found = args.get("--found", ""), answers = args.get("--answers", "");
  if (args.help() || config.empty() || bag.empty() || found.empty() || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: twin_score --config configs/app.yaml --recording FILE.mcap --found FILE.yaml [--answers DIR]\n");
    return args.help() ? 0 : 2;
  }
  const auto app = srf_engine::AppConfig::load(config);
  const std::string urdf = read_urdf(app), urdf_dir = *srf_engine::resolve_package_uri(app.packages(), "package://manipulator_description/urdf");
  const auto recording = twin::read_recording(bag);
  const auto readings = srf_twin::fresh(recording.joints, twin::kArmJoints, twin::kReadingPeriod);
  const srf_twin::Fingertip fingertip(urdf, urdf_dir, "end_effector_link", twin::kArmJoints);
  const srf_twin::Track<srf_engine::msgs::Pose2D> still{{recording.joints.front().first, {}}, {recording.joints.back().first, {}}};

  std::vector<std::pair<const char*, std::string>> rows{{"before", ""}, {"after", found}};
  if (!answers.empty()) rows.emplace_back("floor", answers + "/physics.yaml");
  for (const auto& [label, file] : rows) {
    const auto values = file.empty() ? twin::typical() : twin::from_config(srf_simulator::PhysicsConfig::load(file, app.paths()), urdf);
    srf_twin::Score best;
    for (int i = 0; i < 5; ++i) {  // 이 녹화의 명령 박자는 모른다: 가장 잘 맞는 것으로 (세 줄이 다 그렇다)
      const auto s = srf_twin::score(readings, still, twin::respond(recording, config, values, urdf, 0.01 * i), twin::kArmJoints, fingertip);
      if (i == 0 || s.joint_rms < best.joint_rms) best = s;
    }
    std::printf("%s joint_rms_deg %.3f joint_worst_deg %.2f tip_median_mm %.2f tip_p95_mm %.2f\n", label, best.joint_rms / twin::kDeg, best.joint_worst / twin::kDeg, best.tip.median * 1e3, best.tip.p95 * 1e3);
  }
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
