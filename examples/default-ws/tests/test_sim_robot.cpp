// 월드 파일의 로봇: 팔은 물리로 목표에 가고, 제자리에서 돌면 바퀴가 센 만큼 돈다
#include <array>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>

#include "robots/waffle_pi_arm.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/world.hpp"

#include "test_framework.hpp"

using srf_default_ws::sim::WafflePiArm;

namespace {
std::unique_ptr<srf_simulator::World> make_world() {
  const std::string configs = SRF_DEFAULT_WS_CONFIGS_DIR;
  const auto app = srf_engine::AppConfig::load(configs + "/app.yaml");
  return std::make_unique<srf_simulator::World>(srf_simulator::WorldConfig::load(configs + "/simulator/worlds/maze.yaml", srf_simulator::with_simulator_package(app.paths())),
                                                [](const srf_simulator::RobotConfig& config) { return std::make_unique<WafflePiArm>(config, false, 7); });
}

void run(srf_simulator::World& world, double seconds) {
  for (int k = 0; k < static_cast<int>(seconds / 0.01); ++k) world.step(0.01);
}

void check_arm(const WafflePiArm::Joints& expected, const WafflePiArm& robot) {
  const auto actual = robot.arm_state().position;
  CHECK_EQ(expected.size(), actual.size());
  for (std::size_t i = 0; i < expected.size() && i < actual.size(); ++i) CHECK_NEAR(expected[i], actual[i], 0.05);  // 물리: 팔 무게만큼 조금 처진다
}
}  // namespace

SRF_TEST(waffle_pi_arm_reaches_manual_and_controller_targets) {
  const auto world = make_world();
  auto& robot = dynamic_cast<WafflePiArm&>(*world->find("srf_default_ws"));
  robot.set_manual_arm(true);
  robot.set_arm_target(WafflePiArm::kStow);
  run(*world, 5.0);
  check_arm(WafflePiArm::kStow, robot);
  robot.set_manual_arm(false);
  robot.set_controller_arm_target(WafflePiArm::kHome);
  run(*world, 5.0);
  check_arm(WafflePiArm::kHome, robot);
}

SRF_TEST(waffle_pi_arm_turns_as_far_as_its_wheels_say) {
  const auto world = make_world();
  auto& robot = dynamic_cast<WafflePiArm&>(*world->find("srf_default_ws"));
  run(*world, 1.0);
  srf_engine::msgs::Twist turn;
  turn.angular.z = 0.8;
  robot.set_command(turn);
  run(*world, 1.0);
  const double left = robot.left_position(), right = robot.right_position();
  double turned = 0.0, last = robot.pose.theta;
  for (int k = 0; k < 600; ++k) {
    world->step(0.01);
    turned += std::remainder(robot.pose.theta - last, 2.0 * std::numbers::pi), last = robot.pose.theta;
  }
  const auto& drive = *robot.robot().drive;
  const double counted = drive.wheel_radius * ((robot.right_position() - right) - (robot.left_position() - left)) / drive.wheel_separation;
  CHECK(std::abs(turned) > 3.0);
  CHECK_NEAR(1.0, turned / counted, 0.01);
}
