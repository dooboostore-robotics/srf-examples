// 터틀봇 (TurtleBot3 Waffle Pi): OpenCR (바퀴 · IMU) + LDS (2D 라이다 → scan) + 몸 앞 RealSense. cartographer 는 scan + points
//   몸 (srf_simulator::robots::WheeledRobot) 이 바퀴 미끄러짐 · IMU · 라이다 잡음을 낸다 — 장치 시뮬은 잡음을 끈다 (두 번 넣지 않게)
#include "robots/robot.hpp"
#include "srf_simulator/robots/wheeled_robot.hpp"

SimRobot make_turtlebot(const RobotArgs& a) {
  SimRobot r;
  auto* turtlebot = &dynamic_cast<srf_simulator::robots::WheeledRobot&>(a.body);
  r.robot = turtlebot;
  r.opencr = std::make_unique<opencr_srf::simulator::SimulatedOpenCrHardware>(opencr_srf::simulator::SimulatedOpenCrOptions{false, 42U, {}});
  lds03_srf::simulator::SimulatedLdsOptions lds;
  lds.noisy = false;
  r.lidar = std::make_unique<lds03_srf::simulator::SimulatedLdsHardware>(lds);
  r.engine.robot_description = read_app_urdf("urdf/turtlebot3_waffle_pi.urdf");
  r.engine.wheel_radius = a.config.drive->wheel_radius;
  r.engine.wheel_separation = a.config.drive->wheel_separation;
  r.joints = [turtlebot] { return turtlebot->joint_positions(); };
  return r;
}
