// 계획기 견주기 (창 없이): seed 마다 물건이 다른 작업대에서 같은 길을 계획기마다 보내고, 갔나 · 거절했나 · 닿았나 (참값) 를 센다
//   compare --config configs/app.yaml --world configs/simulator/worlds/random.yaml [--seeds 0-3]     (./run-compare.sh 가 여러 개를 나눠 돌린다)
//   한 줄 = 길 하나: seed 계획기 길 결과 계획(ms) 움직임(s) 닿은 것. 끝에 계획기마다의 합계
#include <array>
#include <cstdio>
#include <exception>
#include <map>
#include <string>
#include <vector>

#include "srf_engine/util/args.hpp"
#include "tools/bench.hpp"

namespace {
using manipulator::Joints;
using manipulator::tools::Bench;

struct Way {
  const char* name;
  Joints from, to;
};
// 물건 사이로 내려간 자세들: 곧게 가면 앞의 물건에 부딪힌다
constexpr Joints kHome{0.0, -1.0, 0.7, 0.3}, kLeft{0.55, -0.4, 0.8, 0.5}, kRight{-0.60, -0.4, 0.8, 0.5}, kFarLeft{1.45, -0.4, 0.8, 0.5}, kHigh{0.05, 0.2, -0.6, 0.6};
constexpr std::array<Way, 5> kWays{{{"home>left", kHome, kLeft}, {"left>right", kLeft, kRight}, {"right>left", kRight, kLeft}, {"far_left>right", kFarLeft, kRight}, {"left>high", kLeft, kHigh}}};

struct Planner {
  const char* name;
  const char* id;
  bool sees;  // 3D 지도를 본다
};
constexpr std::array<Planner, 5> kPlanners{{{"straight_blind", "srf_moveit/JointSpacePlanner", false},  // 물체를 모르고 곧게: 견줄 바탕
                                            {"cartesian", "srf_moveit/CartesianPlanner", true},
                                            {"joint_space", "srf_moveit/JointSpacePlanner", true},
                                            {"rrt_connect", "srf_moveit/RRTConnectPlanner", true},
                                            {"traj_opt", "srf_moveit/TrajOptPlanner", true}}};

struct Total {
  int ways = 0, arrived = 0, refused = 0, missed = 0, touched = 0;
  double plan = 0.0, motion = 0.0;
};

int run(const srf_engine::Args& args) {
  manipulator::sim::SimulationOptions options;
  options.config = args.get("--config", ""), options.world = args.get("--world", "");
  unsigned first = 0, last = 0;
  const std::string seeds = args.get("--seeds", "0-3");
  if (const int got = std::sscanf(seeds.c_str(), "%u-%u", &first, &last); got < 1) throw std::runtime_error("--seeds 는 0-3 처럼");
  else if (got == 1) last = first;
  std::map<std::string, Total> totals;
  for (unsigned seed = first; seed <= last; ++seed) {
    options.world_seed = seed;
    Bench bench(options, 1.0);  // 빨리 감지 않는다: 4 배속이면 사진과 팔 자세의 때가 어긋나 3D 지도에 없는 물체가 생긴다
    const auto began = Bench::Clock::now();
    const std::string looked = bench.look_around(), hit = bench.touched();
    std::printf("# seed %u: %s (%.0f s)%s%s\n", seed, looked.c_str(), Bench::since(began), hit.empty() ? "" : " 닿음 ", hit.c_str()), std::fflush(stdout);
    for (const auto& way : kWays)
      for (const auto& planner : kPlanners) {
        bench.see(true);
        if (bench.off(way.from) > 0.05)
          if (const auto r = bench.go(way.from, "srf_moveit/RRTConnectPlanner"); r.error_code != 0) {
            std::printf("%u %s %s start_refused - - %s\n", seed, planner.name, way.name, r.error_msg.c_str());
            continue;  // 물건이 막은 시작 자세: 세지 않는다
          }
        (void)bench.touched();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        if (const auto resting = bench.touched(); !resting.empty()) {  // 앞 길이 물건에 기대 놓고 갔거나 시작 자세가 스친다: 이 계획기 탓이 아니다
          std::printf("%u %s %s start_touching - - %s\n", seed, planner.name, way.name, resting.c_str());
          continue;
        }
        bench.see(planner.sees);
        auto& total = totals[planner.name];
        const auto asked = Bench::Clock::now();
        const auto planned = bench.go(way.to, planner.id, true);
        const double plan_ms = 1000.0 * Bench::since(asked);
        const auto result = planned.error_code == 0 ? bench.go(way.to, planner.id) : planned;
        const std::string touch = bench.touched();
        const double motion = result.trajectory.points.empty() ? 0.0 : result.trajectory.points.back().time_from_start;
        const bool arrived = result.error_code == 0 && bench.off(way.to) < 0.05;
        ++total.ways, total.plan += plan_ms;
        total.touched += !touch.empty();
        if (arrived) ++total.arrived, total.motion += motion;
        else if (planned.error_code != 0) ++total.refused;
        else ++total.missed;
        std::printf("%u %s %s %s %.0f %.1f %s%s%s\n", seed, planner.name, way.name, arrived ? "arrived" : planned.error_code != 0 ? "refused" : "missed", plan_ms, motion, touch.empty() ? "-" : touch.c_str(), result.error_code != 0 ? " # " : "", result.error_msg.c_str());
        std::fflush(stdout);
      }
  }
  for (const auto& planner : kPlanners) {
    const auto& t = totals[planner.name];
    std::printf("total %s ways %d arrived %d refused %d missed %d touched %d plan_ms_sum %.0f motion_s_sum %.1f\n", planner.name, t.ways, t.arrived, t.refused, t.missed, t.touched, t.plan, t.motion);
  }
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config") || !args.value("--world")) {
    std::fprintf(stderr, "usage: compare --config configs/app.yaml --world configs/simulator/worlds/random.yaml [--seeds 0-3]\n");
    return args.help() ? 0 : 2;
  }
  try {
    return run(args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[compare] %s\n", error.what());
    return 1;
  }
}
