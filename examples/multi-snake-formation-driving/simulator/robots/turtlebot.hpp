#pragma once
// 시뮬레이터의 로봇 한 대 = App 하나 (이름 = 로봇 이름). 월드가 만든 몸에 시뮬레이터의 OpenCR 과 라이다를 달고, 진짜 로봇과 같은 Engine 을 띄운다
#include <string>

#include "engine/engine.hpp"
#include "lds03_srf/simulator/hardware/simulated_lds_hardware.hpp"
#include "opencr_srf/simulator/hardware/simulated_opencr_hardware.hpp"
#include "srf_engine/app.hpp"
#include "srf_simulator/config/robot_config.hpp"
#include "srf_simulator/simulator.hpp"
#include "world/lab_world.hpp"

namespace snake_formation {

class Turtlebot {
 public:
  // options: 그 App 의 설정 (이름 · 네트워크 · 시계)
  Turtlebot(srf_simulator::Simulator& simulator, LabWorld& world, const srf_simulator::RobotConfig& config, const srf_engine::Context::Options& options);

  bool start() { return engine_.start(); }
  void stop();
  void tell_truth();  // 시뮬레이션 스레드: 진짜 자리를 sim/truth 로. 화면과 노드는 쓰지 않는다 (시험이 잰다)
  [[nodiscard]] const srf_simulator::robots::WheeledRobot& body() const { return body_; }
  [[nodiscard]] srf_engine::Node& node() { return node_; }

 private:
  srf_simulator::robots::WheeledRobot& body_;
  srf_engine::App app_;
  opencr_srf::simulator::SimulatedOpenCrHardware opencr_;
  lds03_srf::simulator::SimulatedLdsHardware lidar_;
  srf_engine::Node node_;
  Engine engine_;
};

}  // namespace snake_formation
