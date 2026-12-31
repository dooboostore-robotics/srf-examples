// 얇고 넓은 단단한 것은 press_thin (PickStyle::presses) 을 켰을 때만 눌러 모을 것이 된다. 손에 들어오는 것과 두꺼운 것은 켜도 그대로
//   팔의 모델이 있어야 돈다: test_press_thin artifacts/app.yaml configs/worlds/line.yaml
#include <unistd.h>
#include <QGuiApplication>

#include <cstdio>
#include <cstdlib>
#include <filesystem>

#include "belt_line.hpp"
#include "engine/picking/pick_planner.hpp"
#include "obstacle_map.hpp"
#include "srf_engine/math.hpp"

using namespace openarm_recycling;

namespace {
void check(bool ok, const char* what) {
  if (!ok) std::fprintf(stderr, "failed: %s\n", what), std::exit(1);
}

BeltItem lying(double x, double y, double z) {
  BeltItem item;
  item.name = "item", item.kind = "paper", item.size = {x, y, z}, item.center.translation.z = 0.86 + z / 2;
  return item;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) return std::fprintf(stderr, "usage: test_press_thin artifacts/app.yaml configs/worlds/line.yaml\n"), 2;
  qputenv("QT_QPA_PLATFORM", "offscreen");
  const QGuiApplication application(argc, argv);  // 물건의 겉그림의 글꼴
  const auto config = srf_engine::AppConfig::load(std::filesystem::absolute(argv[1]).string());
  BeltLineOptions options;
  options.world_file = argv[2], options.port = 20000 + getpid() % 10000;  // 옆에서 도는 다른 시험과 안 겹치게
  BeltLine line(config, options);
  line.run(0.01);  // 물리 모델이 선 뒤라야 지도를 그린다
  const auto& robot = line.robots()[0]->body();
  const srf_engine::msgs::Transform stands{{robot.pose.x, robot.pose.y, robot.z}, srf_engine::math::from_yaw(robot.pose.theta)};
  const ArmModel arm(openarm_srf::ArmsConfig::load(config), "left", stands);
  const auto now = robot.joint_positions();
  const auto map = obstacle_map(line.world(), robot.pose);
  const auto scene = arm.scene(map, now);
  const bool onward = srf_engine::math::rotate(stands.rotation, {0.0, 1.0, 0.0}).x > 0.0;  // 왼팔의 쪽이 벨트가 가는 쪽
  const std::array along = onward ? std::array{robot.pose.x + 0.05, robot.pose.x + 0.55} : std::array{robot.pose.x - 0.55, robot.pose.x - 0.05};
  auto pressing = PickStyle::bold();
  pressing.presses = true;
  const PickPlanner off(arm, line.check(), scene, map, line.belt(), {}, along, PickStyle::bold(), line.pace(), now, {}), on(arm, line.check(), scene, map, line.belt(), {}, along, pressing, line.pace(), now, {});
  check(!line.values()["press_thin"].as_bool(), "press_thin is off as it is shipped");
  const auto book = lying(0.15, 0.20, 0.012);
  check(!off.narrowest(book), "off: a wide thin item is left alone");
  const auto pressed = on.narrowest(book);
  check(pressed && *pressed > PickStyle::kWidest, "on: it is pressed, wider than the hand");
  check(!on.narrowest(lying(0.15, 0.20, 0.10)), "on: a thick one is still left alone");
  const auto before = off.narrowest(lying(0.05, 0.20, 0.012)), after = on.narrowest(lying(0.05, 0.20, 0.012));
  check(before && after && *before == *after && *after <= PickStyle::kWidest, "one that fits the hand is gripped the same way");
  std::puts("ok");
}
