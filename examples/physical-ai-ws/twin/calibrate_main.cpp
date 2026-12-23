// 맞추기: 정해진 동작 (arm · base) 의 녹화로 복제의 물리값을 찾는다. 녹화는 진짜 역할 (physical_ai_truth) 것이든 진짜 로봇 것이든 같다
//   physical_ai_twin_calibrate --arm FILE.mcap --base FILE.mcap --out DIR [--threads 4]
//   DIR/found.yaml (물리값) · sigma.yaml (불확실도 1σ, 못 가린 값은 보통 폭 그대로) · report.txt
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "fit.hpp"
#include "replay.hpp"
#include "scan_match.hpp"
#include "scene.hpp"
#include "srf_engine/util/args.hpp"

namespace {
using namespace physical_ai;
using sim::RobotPhysics;
constexpr const char* kArm[] = {"joint1", "joint2", "joint3", "joint4"};
constexpr const char* kWheels[] = {"wheel_left_joint", "wheel_right_joint"};
constexpr double kDegree = sim::kDeg;
constexpr double kFailed = 5.0;  // 잔차 제곱 평균이 이보다 크면 실패

sim::SimulationOptions copy_options(const std::string& motion, const RobotPhysics& physics) {
  auto options = twin::scene(motion);
  options.follower_physics = physics;
  options.noisy = false, options.lidar = false;
  options.status_period = 0.01;
  return options;
}

// 팔: 새로 읽힌 관절 각 (0.1°) · 모터 전류 (0.03 A). drops = 토크를 끄고 떨어뜨린 구간도 볼까
std::vector<double> arm_residuals(const sim::Recording& recording, const sim::Track<srf_engine::msgs::JointState>& readings, const RobotPhysics& physics, double phase, bool drops) {
  const auto twin = sim::respond(recording, copy_options("arm", physics), phase);
  std::vector<double> out;
  const auto effort = [](const sim::Track<srf_engine::msgs::JointState>& track, double t, const std::string& name) {
    const auto at = std::lower_bound(track.begin(), track.end(), t, [](const auto& item, double time) { return item.first < time; });
    return at == track.end() ? NAN : sim::value_of(at->second, name, at->second.effort);
  };
  const auto dropping = [&](double t) {  // 끈 때부터 다시 켜고 자리를 되찾을 때 (1.5 초) 까지
    bool on = true;
    double since = -1e9;
    for (const auto& [time, state] : recording.commands.torque)
      if (time <= t) on = state, since = time;
    return !on || t < since + 1.5;
  };
  for (const auto& [time, state] : readings) {
    if (time < recording.commands.arm.front().first) continue;  // 켜진 자세에서 첫 명령까지는 안 본다
    const bool skip = !drops && dropping(time);  // 길이는 늘 같게: 0 으로 둔다
    for (const char* name : kArm) {
      const double angle = sim::sample(twin.joints, time, name, false) - sim::value_of(state, name, state.position);
      const double current = effort(twin.joints, time, name) - sim::value_of(state, name, state.effort);
      out.push_back(std::isfinite(angle) && !skip ? std::clamp(angle / (0.1 * kDegree), -50.0, 50.0) : 0.0);
      out.push_back(std::isfinite(current) && !skip ? std::clamp(current / 0.03, -5.0, 5.0) : 0.0);  // 정지 마찰로 힘이 갈리는 순간은 덜 믿는다
    }
  }
  return out;
}

// 바퀴: 바퀴 각 (0.01 rad) · 스캔으로 잰 몸 자리 (3 mm, 0.2°)
std::vector<double> base_residuals(const sim::Recording& recording, const sim::Track<srf_engine::msgs::JointState>& readings, const sim::Track<srf_engine::msgs::Pose2D>& body,
                                   const RobotPhysics& physics, double phase) {
  const auto twin = sim::respond(recording, copy_options("base", physics), phase);
  std::vector<double> out;
  const auto& from = readings.front().second;
  for (const auto& [time, state] : readings)
    for (const char* name : kWheels) {
      const double turned = sim::sample(twin.joints, time, name, false) - sim::sample(twin.joints, readings.front().first + 0.05, name, false);
      const double error = turned - (sim::value_of(state, name, state.position) - sim::value_of(from, name, from.position));
      out.push_back(std::isfinite(error) ? error / 0.01 : 0.0);
    }
  for (const auto& [time, pose] : body) {
    const auto at = std::lower_bound(twin.body.begin(), twin.body.end(), time - 1e-6, [](const auto& item, double t) { return item.first < t; });
    const auto copy = sim::relative(twin.body.front().second, at == twin.body.end() ? twin.body.back().second : at->second);
    for (const double error : {(copy.x - pose.x) / 0.003, (copy.y - pose.y) / 0.003, std::remainder(copy.theta - pose.theta, 360.0 * kDegree) / (0.2 * kDegree)}) out.push_back(error);
  }
  return out;
}

// 명령이 팔로 나가는 박자의 어긋남은 녹화에 없다. 박자와 늦음은 서로 바꿔치기되므로 (늦음을 보통 값에 두고 박자만 고르면 틀린 박자에 갇힌다) 둘을 같이 훑는다
//   가장 잘 맞는 박자 (s). physics 의 명령 늦음을 그 짝으로 바꾼다
template <class Residuals>
double best_phase(const Residuals& residuals, RobotPhysics& physics, int threads) {
  struct Try {
    double phase, delay, sum = 0.0;
  };
  std::vector<Try> tries;
  for (int i = 0; i < 6; ++i)
    for (const double off : {-0.01, 0.0, 0.01}) tries.push_back({0.01 * i, std::max(0.0, physics[sim::kCommandDelay] + off)});
  std::atomic<std::size_t> next{0};
  std::vector<std::thread> pool;
  std::vector<std::exception_ptr> errors(tries.size());
  for (int t = 0; t < threads; ++t)
    pool.emplace_back([&] {
      for (std::size_t i; (i = next++) < tries.size();) {
        try {
          auto at = physics;
          at[sim::kCommandDelay] = tries[i].delay;
          for (const double r : residuals(at, tries[i].phase)) tries[i].sum += r * r;
        } catch (...) {
          errors[i] = std::current_exception();
        }
      }
    });
  for (auto& thread : pool) thread.join();
  for (const auto& error : errors) if (error) std::rethrow_exception(error);
  const auto& best = *std::min_element(tries.begin(), tries.end(), [](const Try& a, const Try& b) { return a.sum < b.sum; });
  physics[sim::kCommandDelay] = best.delay;
  return best.phase;
}

int run(const srf_engine::Args& args) {
  const std::string arm = args.get("--arm", ""), base = args.get("--base", ""), folder = args.get("--out", "");
  const int threads = args.get("--threads", 4), iterations = args.get("--iterations", 16);
  if (args.help() || arm.empty() || base.empty() || folder.empty() || iterations < 1 || threads < 1 || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: physical_ai_twin_calibrate --arm FILE.mcap --base FILE.mcap --out DIR [--threads 4] [--iterations 16]\n");
    return args.help() ? 0 : 2;
  }
  std::filesystem::create_directories(folder);
  for (const char* old : {"/found.yaml", "/sigma.yaml"}) std::filesystem::remove(folder + old);  // 실패하면 앞의 값이 새 값처럼 보인다
  const auto began = std::chrono::steady_clock::now();

  auto arm_recording = sim::read_recording(arm);
  const auto arm_readings = sim::fresh(arm_recording.joints);
  if (arm_recording.commands.arm.empty()) throw std::runtime_error("--arm 녹화에 팔 명령 (arm_joint_command) 이 없다");
  // 토크를 끈 시각: 녹화의 상태는 20 Hz 라 50 ms 까지 늦다. 동작을 우리가 시켰으니 동작의 시각을 쓴다
  const auto script = sim::motion("arm");
  const double shift = arm_recording.commands.arm.front().first - script.arm.front().first;
  arm_recording.commands.torque = script.torque;
  for (auto& [time, on] : arm_recording.commands.torque) time += shift;

  std::vector<std::size_t> arm_values;
  for (std::size_t i = sim::kGain1; i < sim::kStatusDelay; ++i) arm_values.push_back(i);  // 늦음은 왕복 (명령 + 상태) 하나로만 보인다 → 상태 늦음은 보통 값에 두고 명령 늦음으로 합을 맞춘다
  RobotPhysics physics;
  twin::Fit arm_fit;
  int replays = 0;
  double before = 0.0;
  // 먼저 떨어뜨린 구간을 빼고 맞춘다: 어디로 떨어지는지는 마찰에 따라 갑자기 갈려서, 값이 멀 때는 기울기가 없다. 가까워진 뒤에 넣는다
  for (const bool drops : {false, true}) {
    const auto cost = [&](const RobotPhysics& p, double phase) { return arm_residuals(arm_recording, arm_readings, p, phase, drops); };
    const double phase = best_phase(cost, physics, threads);
    arm_fit = twin::fit(physics, arm_values, [&](const RobotPhysics& p) { return cost(p, phase); }, threads, 0.1, iterations);
    if (!drops) before = arm_fit.before;
    physics = arm_fit.found, replays += 18 + arm_fit.replays;
  }
  arm_fit.before = before;

  const auto base_recording = sim::read_recording(base);
  const auto base_readings = sim::fresh(base_recording.joints);
  const auto body = twin::scan_poses(base_recording.scans, srf_simulator::robots::robotis::TurtleBot3Manipulation::kLidarMountX);
  if (body.empty() || body.size() < base_recording.scans.size() / 2) throw std::runtime_error("스캔으로 몸 자리를 재지 못했다 (벽이 보여야 한다)");
  std::vector<std::size_t> base_values;
  for (std::size_t i = 0; i < sim::kGain1; ++i) base_values.push_back(i);
  // 바퀴 명령은 50 Hz 로 나간다: 박자가 두 가지라 둘 다 맞춰 보고 잘 맞는 쪽 (보통 값에서 고르면 틀린 박자를 고른다)
  twin::Fit base_fit;
  for (const double phase : {0.0, 0.01}) {
    auto tried = twin::fit(physics, base_values, [&](const RobotPhysics& p) { return base_residuals(base_recording, base_readings, body, p, phase); }, threads, 0.8, iterations);  // 바닥 미끄러짐이 잘게 떨려 좁은 걸음은 떨림만 잰다
    replays += tried.replays;
    if (base_fit.free.empty() || tried.after < base_fit.after) base_fit = std::move(tried);
  }
  physics = base_fit.found;
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  const double played = arm_recording.joints.back().first, driven = base_recording.joints.back().first;

  RobotPhysics sigma;  // 안 맞춘 값은 아래에서 폭으로
  std::string report;
  char line[400];
  const auto add = [&](const char* format, auto... values) { std::snprintf(line, sizeof(line), format, values...), report += line; };
  add("잔차 제곱 평균 (σ 단위)  팔 %.1f → %.2f · 바퀴 %.1f → %.2f\n", arm_fit.before, arm_fit.after, base_fit.before, base_fit.after);
  add("걸린 시간 %.0f s · 되틀기 %d 번 (동작 %.0f s · %.0f s) · 스레드 %d\n\n", seconds, replays, played, driven, threads);
  add("%-18s %10s %10s %10s  %s\n", "값", "보통", "찾은 값", "±1σ", "");
  for (const auto* fit : {&base_fit, &arm_fit})
    for (std::size_t i = 0; i < fit->free.size(); ++i) {
      const auto k = fit->free[i];
      const auto& p = sim::kPhysics[k];
      sigma[k] = fit->sigma[i];
      const bool seen = fit->sigma[i] < 0.5 * p.spread;
      add("%-18s %10.4f %10.4f %10.4f  %s %s\n", p.name, p.typical, physics[k], fit->sigma[i], p.unit, seen ? "" : "가릴 수 없음");
    }
  report += "\n서로 바꿔치기되는 짝 (상관 0.8 넘음: 하나씩은 못 믿고 합 · 비만 안다)\n";
  for (const auto* fit : {&base_fit, &arm_fit})
    for (std::size_t i = 0; i < fit->free.size(); ++i)
      for (std::size_t j = i + 1; j < fit->free.size(); ++j)
        if (std::abs(fit->correlation[i][j]) > 0.8) add("  %s ↔ %s  %.2f\n", sim::kPhysics[fit->free[i]].name, sim::kPhysics[fit->free[j]].name, fit->correlation[i][j]);
  // 늦음은 합만 안다: 나눈 값은 둘 다 상태 늦음의 폭만큼 모른다
  add("\n왕복 늦음 (명령 + 상태) %.1f ms ± %.1f — 어떻게 나뉘는지는 가릴 수 없음\n", (physics[sim::kCommandDelay] + physics[sim::kStatusDelay]) * 1e3, sigma[sim::kCommandDelay] * 1e3);
  sigma[sim::kStatusDelay] = sim::kPhysics[sim::kStatusDelay].spread;
  sigma[sim::kCommandDelay] = std::hypot(sigma[sim::kCommandDelay], sigma[sim::kStatusDelay]);

  std::ofstream(folder + "/report.txt") << report;
  std::fputs(report.c_str(), stdout);
  if (arm_fit.after > kFailed || base_fit.after > kFailed) {  // 찾은 값이 녹화를 설명하지 못한다
    std::fprintf(stderr, "[calibrate] 맞추기 실패: 잔차가 크다 (팔 %.1f · 바퀴 %.1f, 보통 1 아래)\n", arm_fit.after, base_fit.after);
    return 3;  // 못 쓸 값은 남기지 않는다 (report.txt 만)
  }
  physics.save(folder + "/found.yaml", "맞춘 물리값 (physical_ai_twin_calibrate)");
  sigma.save(folder + "/sigma.yaml", "불확실도 1σ");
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
