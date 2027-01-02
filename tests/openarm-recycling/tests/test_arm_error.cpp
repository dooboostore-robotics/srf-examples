// 줄 전체에서: 한 팔의 오류 (던져진 예외) 는 그 팔만 끝낸다. 다른 팔들과 프로그램은 그대로 간다
//   팔의 모델이 있어야 돈다: test_arm_error artifacts/app.yaml configs/simulator/worlds/line.yaml. 실시간으로 1 분쯤
#include <QGuiApplication>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>

#include "belt_line.hpp"
#include "obstacle_map.hpp"
#include "srf_engine/math.hpp"

using namespace openarm_recycling;

namespace {
void check(bool ok, const std::string& what) {
  std::printf("%s: %s\n", ok ? "ok" : "failed", what.c_str()), std::fflush(stdout);
  if (!ok) std::_Exit(1);  // 줄의 스레드들이 돌고 있다
}

class BrokenSource : public ItemSource {
 public:
  [[nodiscard]] std::vector<BeltItem> items() const override { throw std::runtime_error("the items are gone"); }
};
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) return std::fprintf(stderr, "usage: test_arm_error artifacts/app.yaml configs/simulator/worlds/line.yaml\n"), 2;
  qputenv("QT_QPA_PLATFORM", "offscreen");
  const QGuiApplication application(argc, argv);  // 물건의 겉그림의 글꼴
  const auto config = srf_engine::AppConfig::load(std::filesystem::absolute(argv[1]).string());
  BeltLineOptions options;
  options.world_file = argv[2], options.port = 9794;
  BeltLine line(config, options);
  line.pick();

  // 둘째 로봇의 왼팔에 하나 더: 물건을 묻자마자 던진다
  auto& robot = *line.robots()[1];
  const auto& at = robot.body().pose;
  std::map<std::string, double> gains;
  for (const auto& [joint, angle] : robot.body().joint_positions()) gains[joint] = 100.0;
  BrokenSource nothing;
  RobotPicker broken(robot.context(), openarm_srf::ArmsConfig::load(config), line.check(), srf_engine::msgs::Transform{{at.x, at.y, robot.body().z}, srf_engine::math::from_yaw(at.theta)}, obstacle_map(line.world(), at), robot.body().joint_positions(), line.belt(), {{"left", {}}}, nothing, {}, gains, PickStyle::named("bold"), line.pace(), {});
  broken.start();

  line.start();
  std::this_thread::sleep_for(std::chrono::seconds(60));
  broken.stop();
  check(broken.arm(0).stopped() == 1, "an error ends its own arm");
  line.stop();
  for (const auto& picker : line.pickers()) {
    int tried = 0;
    for (std::size_t i = 0; i < picker->arms(); ++i) {
      check(picker->arm(i).stopped() == 0, picker->arm(i).name() + " did not end");
      for (const auto& [kind, count] : picker->arm(i).counts()) tried += count.tried;
    }
    check(picker != line.pickers().front() || tried > 0, picker->arm(0).name() + " and its other arm went on picking");
  }
}
