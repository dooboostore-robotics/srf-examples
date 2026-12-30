// 맞추기: 정해진 동작 (motion arm) 의 녹화로 복제의 물리값을 찾는다. 녹화만 본다 (숨긴 값은 못 본다)
//   twin_calibrate --config configs/app.yaml --arm FILE.mcap --out DIR [--threads 4] [--iterations 16]
//   DIR/found.yaml = 물성 파일 (simulator --physics 로 넣는다) · report.txt
#include <chrono>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <string>

#include "engine/app.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_twin/calibration/calibrate.hpp"
#include "twin/motion.hpp"
#include "twin/physics.hpp"

namespace {
using namespace manipulator;

int run(const srf_engine::Args& args) {
  const std::string config = args.get("--config", ""), arm = args.get("--arm", ""), folder = args.get("--out", "");
  const int threads = args.get("--threads", 4), iterations = args.get("--iterations", 16);
  if (args.help() || config.empty() || arm.empty() || folder.empty() || threads < 1 || iterations < 1 || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: twin_calibrate --config configs/app.yaml --arm FILE.mcap --out DIR [--threads 4] [--iterations 16]\n");
    return args.help() ? 0 : 2;
  }
  std::filesystem::create_directories(folder);
  std::filesystem::remove(folder + "/found.yaml");  // 실패하면 앞의 값이 새 값처럼 보인다
  const auto began = std::chrono::steady_clock::now();
  const std::string urdf = read_urdf(srf_engine::AppConfig::load(config));

  // 토크를 끈 시각: 녹화의 상태는 20 Hz 라 50 ms 까지 늦다. 동작을 우리가 시켰으니 동작의 시각을 쓴다
  auto recording = twin::read_recording(arm);
  const auto script = twin::motion("arm");
  if (recording.commands.arm.size() < script.arm.size()) throw std::runtime_error("--arm 녹화가 정해진 팔 동작 (--motion arm) 이 아니다: 팔 명령이 모자란다");
  recording.commands.arm.erase(recording.commands.arm.begin(), recording.commands.arm.end() - static_cast<std::ptrdiff_t>(script.arm.size()));  // 첫 자세로 간 명령은 뺀다
  const double shift = recording.commands.arm.front().first - script.arm.front().first;
  if (std::abs(recording.commands.arm.back().first - script.arm.back().first - shift) > 0.5) throw std::runtime_error("--arm 녹화가 정해진 팔 동작 (--motion arm) 이 아니다: 팔 명령의 길이가 다르다");
  recording.commands.torque = script.torque;
  for (auto& [time, on] : recording.commands.torque) time += shift;
  std::erase_if(recording.joints, [&](const auto& item) { return item.first < recording.commands.arm.front().first - 1.0; });

  srf_twin::CalibrationSetup setup;
  setup.parameters = twin::kPhysics;
  for (std::size_t i = 0; i < twin::kStatusDelay; ++i) setup.arm_values.push_back(i);  // 늦음은 왕복 하나로만 보인다 → 상태 늦음은 안 맞춘다
  setup.command_delay = twin::kCommandDelay, setup.status_delay = twin::kStatusDelay;
  setup.arm_joints = twin::kArmJoints;
  setup.joint_sigma = 0.1 * twin::kDeg, setup.effort_sigma = 0.03;  // 0.1° · 0.03 A
  setup.reading_period = twin::kReadingPeriod;
  for (int i = 0; i < 6; ++i) setup.arm_phases.push_back(0.01 * i);  // 팔 명령은 20 Hz 로 나간다
  setup.delay_step = 0.01;                                           // OpenCR 루프 10 ms
  setup.respond = [&](const srf_twin::Recording& r, const std::vector<double>& values, double phase) { return twin::respond(r, config, values, urdf, phase); };

  const auto fit = srf_twin::fit_arm(setup, recording, threads, iterations);
  srf_twin::Fit no_wheels;  // 붙박이 팔
  no_wheels.found = fit.found;
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  const auto result = srf_twin::conclude(setup, fit, no_wheels, seconds, recording.joints.back().first - recording.joints.front().first, 0.0, threads);
  std::ofstream(folder + "/report.txt") << result.report;
  std::fputs(result.report.c_str(), stdout);
  if (!result.good) {  // 찾은 값이 녹화를 설명하지 못한다: 못 쓸 값은 남기지 않는다
    std::fprintf(stderr, "[calibrate] 맞추기 실패: 잔차가 크다 (%.1f, 보통 1 아래)\n", fit.after);
    return 3;
  }
  twin::to_config(result.found, urdf).save(folder + "/found.yaml", "맞춘 물리값 (twin_calibrate)");
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    return run(srf_engine::Args(argc, argv));
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[calibrate] %s\n", error.what());
    return 1;
  }
}
