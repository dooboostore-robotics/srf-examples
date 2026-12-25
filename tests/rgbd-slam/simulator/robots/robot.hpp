#pragma once

// 시뮬레이터에 올리는 "손에 든 RealSense" 하나의 설정 (robots/handheld.cpp 가 만든다): 몸 (srf_simulator::robots::FlyingRobot — 자유롭게 걷는 몸으로 쓴다) · URDF · engine 설정.
// 장치는 RealSense (main.cpp 가 대역 카메라를 engine 에 넣는다) 또는 sensors (3D 라이다 — 시뮬레이터 플러그인, 구름을 바로 낸다).
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <sstream>
#include <string>

#include "engine/engine.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/robot.hpp"
#include "srf_simulator/robots/flying_robot.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"
#include "srf_simulator/sim_plugin.hpp"
#include "srf_simulator/world.hpp"

struct SimRobot {
  srf_simulator::SimulatorRobot* robot = nullptr;  // 월드가 가진다
  rgbd_slam::EngineOptions engine;                 // 모델 · 손 높이 (지도 폴더 · 카메라 화각은 main 이 채운다)
  std::function<std::map<std::string, double>()> joints;
  std::string camera_title;
  std::vector<std::unique_ptr<srf_engine::Node>> nodes;  // 몸이 쓰는 노드 — App 보다 먼저 닫힌다 (프로세스 끝의 static 으로 두면 없어진 Context 를 건드려 죽는다)
  std::vector<std::unique_ptr<srf_simulator::ISimPlugin>> sensors;  // RealSense 말고 몸에 단 시뮬 장치 (3D 라이다) — main 이 시뮬레이터에 붙인다
};

// --wave N: 5 초 서 있다가 좌우 (yaw ±30°) · 위아래 (pitch ±25°) · 옆 (roll ±25°) 로 2 초에 한 번씩, N 번씩 흔드는 시간 (s)
inline constexpr double kWavePeriod = 2.0;
inline double wave_seconds(int waves) { return 3.0 * kWavePeriod * waves; }

// 떠서 걷는 몸: srf-simulator 의 작은 쿼드콥터 (drone) 를 height (m) 높이에
inline srf_simulator::RobotConfig body_at(double height) {
  auto config = srf_simulator::RobotConfig::load("package://srf_simulator/robots/drone_robot.yaml", srf_simulator::with_simulator_package({}));
  config.fly->altitude = height;
  return config;
}
inline std::string body_urdf() { return srf_simulator::robots::robots_directory() + "/drone_description/urdf/drone.urdf"; }

struct RobotArgs {
  srf_engine::Context& context;
  srf_simulator::World& world;
  srf_engine::msgs::Pose2D start;
  bool noisy;
  const srf_engine::Args& args;
  double hold_height;  // 월드가 정한 손 높이
  double tilt_deg;     // 손에 든 카메라가 아래로 기운 각 (handheld — SLAM 도 안다: 실기는 시작할 때 바닥을 보고 잰다)
};

SimRobot make_handheld(const RobotArgs& a);
SimRobot make_turtlebot(const RobotArgs& a);  // --body turtlebot: 바퀴 odom 이 있는 몸
SimRobot make_turtlebot2(const RobotArgs& a);  // --body turtlebot2: 같은 몸 + 앞 · 뒤 RealSense 둘 (turtlebot2.urdf)
SimRobot make_handheld2(const RobotArgs& a);   // --body handheld2: 손에 든 RealSense 둘 (앞 + 왼쪽 60°, handheld2.urdf)
SimRobot make_handheld4(const RobotArgs& a);   // --body handheld4: 손에 든 RealSense 넷 (0 · 90 · 180 · 270° = 360° depth 고리, handheld4.urdf)
SimRobot make_handheld_lidar(const RobotArgs& a);  // --body handheld_lidar: 손에 든 3D 라이다 (Mid-360 꼴, handheld_lidar.urdf) — 카메라 없음

inline std::string read_text(const std::string& path) {
  std::ifstream file(path);
  std::stringstream text;
  text << file.rdbuf();
  return text.str();
}
