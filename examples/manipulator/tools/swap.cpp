// 제어기를 도는 중에 바꿔 끼우며 같은 목표들을 보낸다: MoveIt (궤적 제어기) → 배운 정책 하나 → 다른 정책 → 다시 MoveIt
//   swap --config configs/app.yaml --policies DIR[,DIR…] [--targets 20] [--seconds 6] [--speed 4] [--seed 1] [--physics FILE]     (물건 없는 작업대: 정책은 물건을 모른다)
//   한 줄 = 목표 하나. 끝에 정책마다의 합계
#include <cstdio>
#include <exception>
#include <filesystem>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "srf_engine/util/args.hpp"
#include "tools/bench.hpp"

namespace {
using namespace manipulator;

int run(const srf_engine::Args& args) {
  sim::SimulationOptions options;
  options.config = args.get("--config", ""), options.camera = false;
  if (const auto physics = args.get("--physics", ""); !physics.empty()) options.physics = srf_simulator::PhysicsConfig::load(physics, {});  // twin 이 잰 팔로
  tools::Bench bench(options, args.get("--speed", 4.0));
  std::mt19937 random(static_cast<unsigned>(args.get("--seed", 1)));
  std::vector<Joints> targets;
  for (int i = args.get("--targets", 20); i > 0; --i) targets.push_back(bench.sample(random));
  const double seconds = args.get("--seconds", 6.0);
  std::vector<std::string> names{"moveit"};
  std::stringstream list(args.get("--policies", ""));
  for (std::string folder; std::getline(list, folder, ',');) names.push_back(folder);
  names.push_back("moveit");

  std::string on = tools::kTrajectory;
  std::vector<std::string> totals;
  for (const auto& name : names) {
    const std::string wanted = name == "moveit" ? tools::kTrajectory : tools::kPolicy;
    if (name != "moveit") bench.use_policy(std::filesystem::absolute(name));  // 켜진 채로 정책만 바뀐다
    if (wanted != on && !bench.switch_to(wanted, on)) throw std::runtime_error("제어기를 못 바꿨다: " + on + " → " + wanted);
    on = wanted;
    const std::string label = name == "moveit" ? name : std::filesystem::path(name).filename().string();
    int arrived = 0;
    double time = 0.0, off = 0.0, deg = 0.0, fastest = 0.0;
    for (const auto& target : targets) {
      const auto r = name == "moveit" ? bench.go_measured(target, "srf_moveit/JointSpacePlanner", seconds) : bench.reach(target, seconds);
      std::printf("%s %s %.2f s %.1f mm %.1f deg %.2f rad/s %s\n", label.c_str(), r.arrived ? "arrived" : "missed", r.seconds, r.off_mm, r.off_deg, r.fastest, bench.touched().c_str()), std::fflush(stdout);
      arrived += r.arrived, time += r.arrived ? r.seconds : 0.0, off += r.off_mm, deg += r.off_deg, fastest = std::max(fastest, r.fastest);
    }
    char line[256];
    const double n = static_cast<double>(targets.size());
    std::snprintf(line, sizeof line, "total %s targets %zu arrived %d seconds %.2f off_mm %.1f off_deg %.2f fastest %.2f", label.c_str(), targets.size(), arrived, arrived ? time / arrived : 0.0, off / n, deg / n, fastest);
    totals.emplace_back(line);
  }
  for (const auto& line : totals) std::puts(line.c_str());
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config")) {
    std::fprintf(stderr, "usage: swap --config configs/app.yaml --policies DIR[,DIR...] [--targets 20] [--seconds 6] [--speed 4] [--seed 1] [--physics FILE]\n");
    return args.help() ? 0 : 2;
  }
  try {
    return run(args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[swap] %s\n", error.what());
    return 1;
  }
}
