// 맞추기: 정해진 동작 (arm · base) 의 녹화로 복제의 물리값을 찾는다. 녹화는 진짜 역할 (physical_ai_truth) 것이든 진짜 로봇 것이든 같다
//   physical_ai_twin_calibrate --robot NAME --arm FILE.mcap --base FILE.mcap --out DIR [--threads 4]
//   DIR/found.yaml (물리값) · sigma.yaml (불확실도 1σ, 못 가린 값은 보통 폭 그대로) · fit.json (둘을 하나로: 학습의 흔들기가 읽는다) · report.txt
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "fit_json.hpp"
#include "replay.hpp"
#include "robot_cfg.hpp"
#include "scene.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_twin/calibration/calibrate.hpp"

namespace {
using namespace physical_ai;
using sim::RobotPhysics;

RobotPhysics physics_of(const std::vector<double>& values) {
  RobotPhysics out;
  std::copy_n(values.begin(), out.value.size(), out.value.begin());
  return out;
}

srf_twin::CalibrationSetup setup() {
  srf_twin::CalibrationSetup out;
  out.parameters = sim::kPhysics;
  for (std::size_t i = sim::kGain1; i < sim::kStatusDelay; ++i) out.arm_values.push_back(i);  // 늦음은 왕복 (명령 + 상태) 하나로만 보인다 → 상태 늦음은 안 맞춘다
  for (std::size_t i = 0; i < sim::kGain1; ++i) out.base_values.push_back(i);
  out.command_delay = sim::kCommandDelay, out.status_delay = sim::kStatusDelay;
  out.arm_joints = twin::kArmJoints, out.wheel_joints = twin::kWheelJoints;
  out.lidar = twin::kLidar;
  out.joint_sigma = 0.1 * sim::kDeg, out.effort_sigma = 0.03;                                    // 0.1° · 0.03 A
  out.wheel_sigma = 0.01, out.position_sigma = 0.003, out.yaw_sigma = 0.2 * sim::kDeg;
  out.reading_period = twin::kReadingPeriod;
  for (int i = 0; i < 6; ++i) out.arm_phases.push_back(0.01 * i);  // 팔 명령은 20 Hz 로 나간다
  out.base_phases = {0.0, 0.01};                                   // 바퀴 명령은 50 Hz 로 나간다: 박자가 두 가지
  out.delay_step = 0.01;                                           // OpenCR 루프 10 ms
  out.respond = [](const srf_twin::Recording& recording, const std::vector<double>& values, double phase) {
    auto options = twin::scene("arm");  // base 도 같은 판이다
    options.follower_physics = physics_of(values);
    options.noisy = false, options.lidar = false;
    options.status_period = 0.01;
    return sim::respond(recording, options, phase);
  };
  return out;
}

int run(const srf_engine::Args& args) {
  const std::string arm = args.get("--arm", ""), base = args.get("--base", ""), folder = args.get("--out", ""), robot = args.get("--robot", "");
  const int threads = args.get("--threads", 4), iterations = args.get("--iterations", 16);
  if (args.help() || robot.empty() || arm.empty() || base.empty() || folder.empty() || iterations < 1 || threads < 1 || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: physical_ai_twin_calibrate --robot NAME --arm FILE.mcap --base FILE.mcap --out DIR [--threads 4] [--iterations 16]\n"
                         "  --robot: 녹화한 로봇의 이름 (진짜 역할이면 truth-<씨>). fit.json 에 적고, 학습은 자기 로봇의 것만 읽는다\n");
    return args.help() ? 0 : 2;
  }
  std::filesystem::create_directories(folder);
  for (const char* old : {"/found.yaml", "/sigma.yaml", "/fit.json"}) std::filesystem::remove(folder + old);  // 실패하면 앞의 값이 새 값처럼 보인다
  const auto began = std::chrono::steady_clock::now();

  auto arm_recording = sim::read_recording(arm);
  if (arm_recording.commands.arm.empty()) throw std::runtime_error("--arm 녹화에 팔 명령 (arm_joint_command) 이 없다");
  // 토크를 끈 시각: 녹화의 상태는 20 Hz 라 50 ms 까지 늦다. 동작을 우리가 시켰으니 동작의 시각을 쓴다
  const auto script = sim::motion("arm");
  const auto length = [](const auto& track) { return track.back().first - track.front().first; };
  if (std::abs(length(arm_recording.commands.arm) - length(script.arm)) > 0.5) throw std::runtime_error("--arm 녹화가 정해진 팔 동작 (--motion arm) 이 아니다: 팔 명령의 길이가 다르다");
  const double shift = arm_recording.commands.arm.front().first - script.arm.front().first;
  arm_recording.commands.torque = script.torque;
  for (auto& [time, on] : arm_recording.commands.torque) time += shift;

  const auto calibration = setup();
  const auto arm_fit = srf_twin::fit_arm(calibration, arm_recording, threads, iterations);
  const auto base_recording = sim::read_recording(base);
  const auto base_fit = srf_twin::fit_base(calibration, base_recording, arm_fit.found, threads, iterations);
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  const auto result = srf_twin::conclude(calibration, arm_fit, base_fit, seconds, arm_recording.joints.back().first, base_recording.joints.back().first, threads);

  std::ofstream(folder + "/report.txt") << result.report;
  std::fputs(result.report.c_str(), stdout);
  if (!result.good) {  // 찾은 값이 녹화를 설명하지 못한다
    std::fprintf(stderr, "[calibrate] 맞추기 실패: 잔차가 크다 (팔 %.1f · 바퀴 %.1f, 보통 1 아래)\n", arm_fit.after, base_fit.after);
    return 3;  // 못 쓸 값은 남기지 않는다 (report.txt 만)
  }
  physics_of(result.found).save(folder + "/found.yaml", "맞춘 물리값 (physical_ai_twin_calibrate)");
  physics_of(result.sigma).save(folder + "/sigma.yaml", "불확실도 1σ");
  std::ofstream file(folder + "/fit.json");
  file << twin::fit_json(robot, {arm, base}, result).dump() << "\n";
  if (!file.flush()) throw std::runtime_error(folder + "/fit.json 을 쓰지 못했다");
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
