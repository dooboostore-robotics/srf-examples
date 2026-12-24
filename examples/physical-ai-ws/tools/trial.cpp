// 숫자 표: 따라가기 오차 · 지연, 집기 성공 횟수, 바퀴 어긋남, 토크를 끈 팔의 처짐. 창 없이, 실제 시간보다 빠르게 돈다.
//   physical_ai_trial [--seeds 8] [--status-period 0.05] [--leader-wheel-radius 0.033]
#include <cmath>
#include <cstdio>

#include "srf_engine/util/args.hpp"
#include "trial.hpp"

using namespace physical_ai::sim;

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  const int seeds = args.get("--seeds", 8);
  SimulationOptions options;
  options.status_period = args.get("--status-period", options.status_period);
  options.leader_wheel_radius = args.get("--leader-wheel-radius", options.leader_wheel_radius);
  constexpr double kDegrees = 180.0 / 3.14159265358979323846;
  std::printf("OpenCR 상태 주기 %.0f ms · 리더 엔진이 아는 바퀴 반지름 %.4f m (진짜 0.0330)\n", options.status_period * 1e3, options.leader_wheel_radius);

  static constexpr const char* kNames[] = {"joint1", "joint2", "joint3", "joint4", "gripper"};
  for (const auto& [name, pick] : {std::pair{"팔만 집기", Pick::Arm}, std::pair{"다가가서 집기 — 팔로워를 안 보고", Pick::Blind}, std::pair{"다가가서 집기 — 팔로워가 선 자리를 보고", Pick::Look}}) {
    std::printf("\n[%s]\n", name);
    int picked = 0;
    Tracking all;
    for (int seed = 1; seed <= seeds; ++seed) {
      const Trial t = run_pick(static_cast<std::uint32_t>(seed), pick, options);
      picked += t.picked ? 1 : 0;
      std::printf("  씨 %d  %s  들린 높이 %5.1f cm  팔로워 어긋남 x %+6.1f y %+6.1f mm yaw %+5.2f°  %s\n", seed, t.picked ? "성공" : "실패", t.lifted * 100, t.drift.x * 1e3, t.drift.y * 1e3,
                  t.drift.yaw * kDegrees, t.error.c_str());
      all.append(t.tracking);
    }
    std::printf("  성공 %d / %d\n", picked, seeds);
    for (std::size_t j = 0; j < 5; ++j) {
      const double unit = j == 4 ? 1e3 : kDegrees;
      const int lag = all.lag(j);
      const srf_twin::Spread raw = all.error(j), late = all.error(j, static_cast<std::size_t>(std::max(0, lag)));
      std::printf("  %-8s 어긋남 중앙 %5.2f · 95%% %5.2f · 최대 %5.2f %s   지연 %4d ms   지연을 빼면 중앙 %5.2f · 95%% %5.2f\n", kNames[j], raw.median * unit, raw.p95 * unit, raw.max * unit, j == 4 ? "mm" : "° ",
                  lag < 0 ? -1 : lag * 10, late.median * unit, late.p95 * unit);
    }
  }
  for (const auto& [name, distance, turn, speed] : {std::tuple{"직진 2 m", 2.0, 0.0, 0.07}, std::tuple{"제자리 90°", 0.0, 90.0 / kDegrees, 0.07}, std::tuple{"직진 2 m, 빨리 밀기 (평균 0.12 m/s)", 2.0, 0.0, 0.12}}) {
    std::printf("\n[%s — 바퀴만]\n", name);
    std::vector<double> x, y, yaw;
    for (int seed = 1; seed <= seeds; ++seed) {
      const Trial t = run_drive(static_cast<std::uint32_t>(seed), distance, turn, speed, options);
      std::printf("  씨 %d  리더 x %6.3f y %+6.3f m yaw %+6.2f°   팔로워 − 리더: x %+6.1f y %+6.1f mm yaw %+5.2f°  %s\n", seed, t.leader_moved.x, t.leader_moved.y, t.leader_moved.theta * kDegrees, t.drift.x * 1e3,
                  t.drift.y * 1e3, t.drift.yaw * kDegrees, t.error.c_str());
      std::printf("        바퀴로 잰 것: 리더 %6.3f m %+6.2f° → 준 명령 %6.3f m %+6.2f° → 팔로워 %6.3f m %+6.2f°\n", t.leader_odom.x, t.leader_odom.theta * kDegrees, t.commanded_distance, t.commanded_turn * kDegrees,
                  t.follower_odom.x, t.follower_odom.theta * kDegrees);
      x.push_back(t.drift.x), y.push_back(t.drift.y), yaw.push_back(t.drift.yaw);
    }
    std::printf("  크기 중앙 (최대): x %.1f (%.1f) · y %.1f (%.1f) mm · yaw %.2f (%.2f)°\n", srf_twin::spread(x).median * 1e3, srf_twin::spread(x).max * 1e3, srf_twin::spread(y).median * 1e3, srf_twin::spread(y).max * 1e3, srf_twin::spread(yaw).median * kDegrees,
                srf_twin::spread(yaw).max * kDegrees);
  }
  {
    std::printf("\n[토크를 끈 팔에서 손을 놓으면]\n");
    options.desk = false;
    Simulation sim(options);
    sim.run(1.0);
    Operator person(sim, {}, false, false);
    while (!person.done()) sim.step(), person.step();
    person.let_go();
    for (const double t : {0.0, 0.1, 0.2, 0.5, 1.0, 2.0}) {
      static double last = 0.0;
      sim.run(t - last), last = t;
      const auto q = sim.leader().body->arm_state().position;
      std::printf("  %.1f s  joint1 %+6.1f  joint2 %+6.1f  joint3 %+6.1f  joint4 %+6.1f °\n", t, q[0] * kDegrees, q[1] * kDegrees, q[2] * kDegrees, q[3] * kDegrees);
    }
  }
  return 0;
}
