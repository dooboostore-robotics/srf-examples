#pragma once

// 시뮬레이터에 올리는 로봇 하나의 설정. 로봇마다 파일 하나 (turtlebot.cpp · turtlebot_manipulator.cpp · drone.cpp) 가 SimRobot 을 만들어 준다 —
// main.cpp 는 --robots 로 고르기만 하고, 로봇마다 다른 것 (모델 · 하드웨어 시뮬 장치 · 센서 자리 · engine 설정 · 화면 탭) 은 전부 여기에 담긴다.
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "engine/engine.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"
#include "lds03_srf/sim/simulated_lds.hpp"
#include "opencr_srf/sim/simulated_opencr.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/robot.hpp"
#include "srf_simulator/scene/sim_ui_plugin.hpp"
#include "srf_simulator/world.hpp"
#include "world/world_profile.hpp"

struct SimRobot {
  srf_simulator::SimulatorRobot* robot = nullptr;            // 월드가 가진다
  // 하드웨어 시뮬 (각 하드웨어 레포의 sim/ — srf-simulator 플러그인): 로봇의 장착 자리에 붙고, engine 에 넣으면 실기와 같은 드라이버 노드
  //   (OpenCrNode · Lds03Node) 가 탄다. 없는 로봇은 비운다. 카메라 (realsense-srf/sim) 는 main 이 로봇마다 만든다 (engine.camera_*_frame · mesh_dir)
  std::unique_ptr<opencr_srf::sim::SimulatedOpenCr> opencr;  // 바퀴 · IMU · 팔
  std::unique_ptr<lds03_srf::sim::SimulatedLds> lidar;       // 2D 라이다
  std::vector<std::unique_ptr<srf_engine::Node>> drivers;    // 드라이버 라이브러리가 없는 장치의 자리 (드론의 비행 컨트롤러: cmd_vel 을 받고 odom · TF 를 낸다)
  multi_control::EngineOptions engine;                  // 이 로봇의 engine 설정 (모델 · 바퀴 · cartographer 입력). 지도 폴더는 main 이 채운다
  // 관절값 (URDF 의 관절 이름 → 값): 장면에 로봇을 그릴 때 (render::RobotMesh) 쓴다
  std::function<std::map<std::string, double>()> joints;
  bool lidar3d = false;    // lidar_link (몸 위 7 cm) 에서 3D 라이다 → lidar/points
  std::string picam_link = "camera_rgb_optical_frame";  // URDF 의 앞 파이캠 광학 프레임. RealSense 는 engine.camera_color_frame · camera_depth_frame (메시지의 frame_id 와 같은 이름)
  // 이 로봇의 화면 플러그인 (창 오른쪽 탭 — 팔 슬라이더 등, panels/). 없으면 비운다
  std::function<std::unique_ptr<srf_simulator::ISimUiPlugin>(const std::string& robot_name)> ui;
};

struct RobotArgs {
  srf_engine::Context& context;
  srf_simulator::World& world;
  srf_engine::msgs::Pose2D start;
  bool noisy;
  const srf_engine::Args& args;  // 로봇마다의 옵션 (--altitude …)
  const multi_control::sim::WorldProfile& profile;  // 고른 월드 (드론 높이 …)
};

SimRobot make_turtlebot(const RobotArgs& a);              // 2D 라이다 + 몸 앞 카메라
SimRobot make_turtlebot_manipulator(const RobotArgs& a);  // 2D 라이다 + 팔, 손목 카메라
SimRobot make_drone(const RobotArgs& a, bool lidar3d);    // 카메라 (30° 아래) [+ 3D 라이다]

// srf-simulator/data 의 URDF 본문 (xacro 의 이름 앞머리는 비운다)
// 이 앱의 몸 설명 (engine/description/multi_control_description — srf-simulator 가 주는 로봇 URDF 를 복사해 고친 것)
inline std::string read_app_urdf(const std::string& relative) {
  std::ifstream file(std::string(MULTI_CONTROL_DESCRIPTION_DIR) + "/multi_control_description/" + relative);
  std::stringstream text;
  text << file.rdbuf();
  return text.str();
}
