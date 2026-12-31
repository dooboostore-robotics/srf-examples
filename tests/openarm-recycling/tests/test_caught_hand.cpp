// 줄 전체에서: 집으러 내려간 손이 무엇에 걸리면 밀지 않고 위로 빠진다. 로봇은 스스로 서지 않고 계속 집는다
//   팔의 모델이 있어야 돈다: test_caught_hand artifacts/app.yaml configs/worlds/line.yaml. 실시간으로 2 분쯤
#include <QGuiApplication>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>

#include "belt_line.hpp"
#include "engine/planning/arm_model.hpp"
#include "srf_engine/math.hpp"

using namespace openarm_recycling;
using State = srf_engine::msgs::control::JointTrajectoryControllerState;

namespace {
void check(bool ok, const std::string& what) {
  std::printf("%s: %s\n", ok ? "ok" : "failed", what.c_str()), std::fflush(stdout);
  if (!ok) std::_Exit(1);  // 줄의 스레드들이 돌고 있다
}

// 벨트에 박힌 기둥: 길을 찾는 쪽은 모른다 (지도는 켤 때 만든다)
srf_simulator::ObjectConfig post(double x, double y, double z) {
  srf_simulator::SolidPart part;
  part.a = 0.015, part.b = 0.06, part.height = 0.25;
  srf_simulator::ObjectConfig out;
  out.name = "post", out.parts.emplace_back("", part);
  out.pose.x = x, out.pose.y = y, out.pose.z = z;
  return out;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) return std::fprintf(stderr, "usage: test_caught_hand artifacts/app.yaml configs/worlds/line.yaml\n"), 2;
  qputenv("QT_QPA_PLATFORM", "offscreen");
  const QGuiApplication application(argc, argv);  // 물건의 겉그림의 글꼴
  constexpr double kAhead = 0.09, kStep = 0.01;    // m: 손이 가는 쪽으로 이만큼 앞에, s
  constexpr double kPushed = 0.23;                 // rad: 걸린 손을 이보다 밀지 않는다. 길은 손목의 끝에서 이만큼 남긴다 (ArmModel 의 kWrist)
  const auto config = srf_engine::AppConfig::load(std::filesystem::absolute(argv[1]).string());
  const auto arms = openarm_srf::ArmsConfig::load(config);
  BeltLineOptions options;
  options.world_file = argv[2], options.port = 9798;
  BeltLine line(config, options);
  line.pick();
  auto& robot = *line.robots().front();
  const auto& picker = *line.pickers().front();
  const auto& at = robot.body().pose;

  std::mutex mutex;
  double pushed = 0.0;  // rad: 시킨 자리에서 가장 멀었던 관절
  srf_engine::Subscription<State> states[2];
  for (const int i : {0, 1}) states[i] = robot.context().topics().subscribe<State>(std::string(i == 0 ? "left" : "right") + "_joint_trajectory_controller/state", [&](const State& state) {
    const std::lock_guard lock(mutex);
    for (const double error : state.error.positions) pushed = std::max(pushed, std::abs(error));
  });

  auto next = std::chrono::steady_clock::now();
  const auto run = [&](double seconds, const auto& done) {  // 실시간으로, 이 스레드에서: 도는 중에 기둥을 세운다
    for (double t = 0.0; t < seconds; t += kStep) {
      line.run(kStep);
      if (done()) return true;
      std::this_thread::sleep_until(next += std::chrono::milliseconds(10));
    }
    return false;
  };
  std::size_t arm = 0;
  check(run(150.0, [&] {
    for (arm = 0; arm < picker.arms(); ++arm) if (picker.arm(arm).doing() == Doing::Descends) return true;
    return false;
  }), "a hand goes down");
  const std::string side = picker.arm(arm).name().ends_with("left") ? "left" : "right";
  const ArmModel model(arms, side, {{at.x, at.y, robot.body().z}, srf_engine::math::from_yaw(at.theta)});
  const auto hand = model.tip(model.of(robot.body().joint_positions())).translation;
  line.world().add(post(hand.x + kAhead, hand.y, line.belt().top));
  { const std::lock_guard lock(mutex); pushed = 0.0; }
  run(6.0, [] { return false; });
  { const std::lock_guard lock(mutex); std::printf("the %s hand was pushed %.3f rad off\n", side.c_str(), pushed); check(pushed < kPushed, "a hand that is held back is not pushed on"); }
  line.world().remove(line.world().find("post"));
  run(20.0, [] { return false; });
  line.stop();
  check(picker.arm(arm).backed_off() == 1, "it went up");
  for (std::size_t i = 0; i < picker.arms(); ++i) check(picker.arm(i).stopped() == 0, picker.arm(i).name() + " did not end");
}
