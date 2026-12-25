// 터틀봇 (TurtleBot3 Waffle Pi): OpenCR (바퀴 · IMU) + LDS (2D 라이다 → scan) + 몸 앞 RealSense. cartographer 는 scan + points
//   몸 (srf_simulator::robots::robotis::TurtleBot3WafflePi) 이 바퀴 미끄러짐 · IMU · 라이다 잡음을 낸다 — 장치 시뮬은 잡음을 끈다 (두 번 넣지 않게)
#include "robots/robot.hpp"
#include "srf_simulator/robots/robotis/turtlebot3_waffle_pi/turtlebot3_waffle_pi.hpp"

SimRobot make_turtlebot(const RobotArgs& a) {
  SimRobot r;
  auto* turtlebot = static_cast<srf_simulator::robots::robotis::TurtleBot3WafflePi*>(a.world.add(std::make_unique<srf_simulator::robots::robotis::TurtleBot3WafflePi>(a.noisy, 42U, std::string(POINTS_MAP_SURFACE_DESCRIPTION_DIR) + "/points_map_surface_description/urdf/turtlebot3_waffle_pi.urdf"), a.start));
  r.robot = turtlebot;
  r.opencr = std::make_unique<opencr_srf::sim::SimulatedOpenCr>(opencr_srf::sim::SimulatedOpenCrOptions{false, 42U, {}});
  lds03_srf::sim::SimulatedLdsOptions lds;
  lds.noisy = false;
  r.lidar = std::make_unique<lds03_srf::sim::SimulatedLds>(lds);
  r.engine.robot_description = read_app_urdf("urdf/turtlebot3_waffle_pi.urdf");
  r.engine.wheel_radius = srf_simulator::robots::robotis::TurtleBot3WafflePi::kWheelRadius;
  r.engine.wheel_separation = srf_simulator::robots::robotis::TurtleBot3WafflePi::kWheelSeparation;
  r.joints = [turtlebot] { return turtlebot->joint_positions(); };
  return r;
}
