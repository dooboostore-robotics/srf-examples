// 진실 화면의 월드: 켠 뒤에 들어온 것 (창의 손 · 비) 도 그려지고, 지진은 로봇까지 흔든다
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/god.hpp"
#include "test_framework.hpp"
#include "world/lab_world.hpp"

using srf_simulator::GodInput;

namespace {
struct Lab {
  snake_formation::LabWorld world{srf_simulator::WorldConfig::load(SNAKE_FORMATION_ROOT "/configs/simulator/worlds/lab.yaml", {{{"srf_simulator", SNAKE_FORMATION_ROOT "/../../libs/srf-simulator/data"}, {"snake_formation_description", SNAKE_FORMATION_ROOT "/configs/robots/snake_formation_description"}}, SNAKE_FORMATION_ROOT "/configs"}), false};
  std::shared_ptr<srf_simulator::GodLink> link = std::make_shared<srf_simulator::GodLink>();

  void run(double seconds) {
    for (double t = 0.0; t < seconds; t += 0.01) world.step(0.01);
  }
  [[nodiscard]] std::size_t drawn() const {
    std::vector<srf_simulator::render::Instance> out;
    world.draw(out);
    return out.size();
  }
};
}  // namespace

SRF_TEST(the_hand_and_the_rain_are_drawn) {
  Lab lab;
  lab.run(0.1);
  const auto before = lab.drawn();
  lab.world.add(std::make_unique<srf_simulator::God>(lab.link));
  auto& in = lab.link->input;
  in.present = true, in.eye = {0.0, 5.4, 3.0}, in.look = {0.0, 0.0, -1.0};
  lab.run(0.2);
  CHECK(lab.drawn() > before + 10);  // the fingers
  in.tool = GodInput::Tool::Rain;
  lab.run(0.2);
  const auto cloud = lab.drawn();
  CHECK(cloud > before);
  in.push = true;
  lab.run(1.0);
  CHECK(lab.drawn() > cloud + 10);  // the drops
}

SRF_TEST(an_earthquake_shakes_the_robots) {
  for (const double strength : {20.0, 100.0}) {
    Lab lab;
    lab.world.add(std::make_unique<srf_simulator::God>(lab.link));
    auto& in = lab.link->input;
    in.present = true, in.eye = {0.0, 5.4, 3.0}, in.look = {0.0, 0.0, -1.0};
    in.tool = GodInput::Tool::Quake, in.strength = strength;
    lab.run(1.0);
    auto& robot = lab.world.turtlebot("pak");
    const auto* chair = lab.world.find("chair_1");
    const auto at = robot.pose, chair_at = chair->pose;
    double far = 0.0, tilt = 0.0, chair_far = 0.0;
    in.push = true;
    for (int i = 0; i < 300; ++i) {
      lab.run(0.01);
      far = std::max(far, std::hypot(robot.pose.x - at.x, robot.pose.y - at.y)), chair_far = std::max(chair_far, std::hypot(chair->pose.x - chair_at.x, chair->pose.y - chair_at.y));
      const auto& q = robot.orientation;
      tilt = std::max(tilt, std::acos(std::clamp(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]), -1.0, 1.0)));
    }
    std::printf("  %4.0f N (%.1f m/s2): the robot %.1f cm, tilted %.1f deg; a chair %.1f cm\n", strength, 0.1 * strength, 100.0 * far, tilt * 57.3, 100.0 * chair_far);
    CHECK(strength < 50.0 ? far < 0.01 : far > 0.1);  // the tires hold in a weak one
  }
}
