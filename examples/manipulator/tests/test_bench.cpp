// 앱 전체를 시뮬레이터로 둘러보고 궤적으로 가기 → 도는 중에 정책으로 · 정책 바꾸기 → 다시 궤적으로
#include <chrono>
#include <future>
#include <string>

#include "test_framework.hpp"
#include "tools/bench.hpp"

using namespace manipulator;

SRF_TEST(planners_reach_the_goal_and_the_policy_takes_over_and_gives_back) {
  const std::string folder = MANIPULATOR_FOLDER;
  sim::SimulationOptions options;
  options.config = folder + "/configs/app.yaml", options.noisy = false;
  tools::Bench bench(options, 1.0);  // 빨리 감으면 3D 지도에 없는 물체가 생긴다 (tools/compare.cpp)
  const Joints a{0.6, -0.4, 0.4, 0.6}, b{-0.6, 0.1, 0.0, 0.5};
  CHECK_EQ(0U, bench.look_around().rfind("둘러보기 끝", 0));  // 3D 지도: 아래 둘은 이것이 있어야 계획한다
  bench.see(true);
  for (const char* planner : {"srf_moveit/JointSpacePlanner", "srf_moveit/RRTConnectPlanner", "srf_moveit/TrajOptPlanner"}) {
    const auto& to = std::string(planner).find("RRT") == std::string::npos ? a : b;
    const auto result = bench.go(to, planner);
    CHECK_EQ(std::string("0"), std::to_string(result.error_code) + (result.error_code == 0 ? "" : " " + result.error_msg));
    CHECK(bench.off(to) < 0.06);  // 팔이 제 무게로 처지는 몫 (1° 남짓) 이 있다
  }

  CHECK(bench.switch_to(tools::kPolicy, tools::kTrajectory));
  CHECK(!bench.switch_to(tools::kTrajectory, "no_such_controller"));
  CHECK(bench.reach(b, 5.0).off_mm < 15.0);
  // 도는 중에 정책을 바꾼다. 전에 여기서 제어 스레드와 파라미터 저장소가 서로를 기다려 멈췄다
  auto swaps = std::async(std::launch::async, [&] { for (int i = 0; i < 6; ++i) bench.use_policy(folder + "/artifacts/ml/rl_reach/" + (i % 2 == 0 ? "gentle" : "fast")); });
  const auto swapped = swaps.wait_for(std::chrono::seconds(60));
  if (swapped != std::future_status::ready) std::fprintf(stderr, "정책 바꾸기가 멈췄다\n"), std::_Exit(1);  // 멈춘 스레드는 기다릴 수 없다
  swaps.get();
  CHECK(bench.reach(a, 5.0).off_mm < 15.0);
  CHECK_THROWS_AS(bench.use_policy("/no/such/policy"), std::exception);
  CHECK(bench.reach(b, 5.0).off_mm < 15.0);  // 거절된 뒤에도 쓰던 정책으로 돈다

  CHECK(bench.switch_to(tools::kTrajectory, tools::kPolicy));
  CHECK_EQ(0, bench.go(a, "srf_moveit/JointSpacePlanner").error_code);
  CHECK(bench.off(a) < 0.06);
}
