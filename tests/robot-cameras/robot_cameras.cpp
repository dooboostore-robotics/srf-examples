#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "picam_srf/sim/simulated_picam.hpp"
#include "realsense_srf/sim/simulated_realsense.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"
#include "test_framework.hpp"

namespace {
const std::string kUrdf = R"(<robot name="r"><link name="base_footprint"/><link name="wrist"/><link name="front"/>
<joint name="w" type="fixed"><parent link="base_footprint"/><child link="wrist"/><origin xyz="0.1 0 0.3" rpy="-1.5707963 0 -1.5707963"/></joint>
<joint name="f" type="fixed"><parent link="base_footprint"/><child link="front"/><origin xyz="0.1 0 0.1" rpy="-1.5707963 0 -1.5707963"/></joint></robot>)";

struct Seen {
  int color = 0, depth = 0, front = 0;
};
}  // namespace

SRF_TEST(a_robot_with_a_realsense_and_a_picam_gets_the_frames_of_both) {
  srf_simulator::World world(srf_simulator::WorldConfig::load("package://srf_simulator/worlds/maze.yaml", srf_simulator::with_simulator_package({})));
  auto& robot = static_cast<srf_simulator::robots::ArmRobot&>(*world.add(std::make_unique<srf_simulator::robots::ArmRobot>(
      srf_simulator::RobotConfig::load("package://srf_simulator/robots/turtlebot3_manipulation_robot.yaml", srf_simulator::with_simulator_package({})),
      srf_simulator::robots::robots_directory() + "/robotis/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf")));
  realsense_srf::sim::SimulatedRealSenseOptions wrist;
  wrist.urdf_text = kUrdf, wrist.color_link = wrist.depth_link = "wrist", wrist.width = 160, wrist.height = 90;
  realsense_srf::sim::SimulatedRealSense realsense(wrist);
  picam_srf::sim::SimulatedPicamOptions front;
  front.urdf_text = kUrdf, front.link = "front", front.width = 160, front.height = 120;
  picam_srf::sim::SimulatedPicam picam(front);
  realsense.attach(robot, nullptr, &world);
  picam.attach(robot, nullptr, &world);
  realsense.connect();
  picam.connect();

  const auto run = [&] {  // 2 s 를 실시간의 반쯤으로
    Seen seen;
    for (int i = 0; i < 200; ++i) {
      world.step(0.01);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      seen.color += realsense.take_color().has_value();
      seen.depth += realsense.take_depth().has_value();
      seen.front += picam.wait_image(0.0).has_value();
    }
    return seen;
  };
  // CPU 로 그리는 기계 (CI) 는 첫 장까지 몇 초가 걸린다: 셋 다 한 장씩 나온 뒤부터 센다
  Seen first;
  for (int i = 0; i < 10 && !(first.color > 0 && first.depth > 0 && first.front > 0); ++i) {
    const Seen more = run();
    first.color += more.color, first.depth += more.depth, first.front += more.front;
  }
  const Seen both = run();
  std::printf("both: color %d depth %d front %d\n", both.color, both.depth, both.front);
  CHECK(both.color > 5 && both.depth > 5);
  CHECK(both.front > 5);

  picam.detach();  // 하나를 떼도 다른 하나는 그대로
  (void)run();     // 그리던 장이 빠져나온다
  const Seen one = run();
  std::printf("picam detached: color %d depth %d front %d\n", one.color, one.depth, one.front);
  CHECK(one.color > 5 && one.depth > 5);
  CHECK_EQ(0, one.front);
  realsense.detach();
  realsense.disconnect();
  picam.disconnect();
}
