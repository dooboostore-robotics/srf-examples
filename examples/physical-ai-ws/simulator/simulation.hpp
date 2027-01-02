#pragma once
// 월드 하나에 leader · follower 두 대. 로봇마다 App · 실기와 같은 Engine · 시뮬 장치. 시뮬레이터 (main.cpp) · 시험 · 되틀기 (tools/) 가 같이 쓴다.
//   시뮬 시계 + inline 실행기라 step() 한 번에 물리 → 센서 → 컨트롤러 → 노드가 차례로 다 돈다 (network 가 아니면 결정적)
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "engine/engine.hpp"
#include "engine/robot_config.hpp"
#include "lds03_srf/simulator/hardware/simulated_lds_hardware.hpp"
#include "opencr_srf/simulator/hardware/simulated_opencr_hardware.hpp"
#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"
#include "robots/hand_guided_turtlebot.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/simulator.hpp"
#include "world/physical_ai_world.hpp"

namespace physical_ai::sim {

struct SimulationOptions {
  std::uint32_t seed = 42;
  bool noisy = true;
  std::string world;                                          // 월드 파일. 비면 configs/simulator/worlds 에서 아래 셋으로 고른다 (desk · room · desk-room · room-seams …, 셋 다 아니면 floor)
  bool desk = true, room = false, seams = false;              // 책상과 물체 셋 · 벽 · 바닥 이음매 (seams 는 room 과 같이)
  bool with_leader = true;                                    // 거짓 = 팔로워만 (되틀기)
  bool wrist_camera = false;                                  // 로봇마다 손목 D435 의 영상 · 깊이 · 점구름. 꺼도 카메라의 무게 · 모양은 몸에 있다
  bool desk_camera = false;                                   // 책상 옆에 세워 팔로워를 보는 RealSense
  bool network = false;                                       // App 을 네트워크에 연다 — 리더 링크도 실기처럼 TCP 로
  int port = 9000;                                            // 리더, 팔로워는 +1
  bool remote_commands = true;                                // 거짓 = 밖에서 온 이동 · 팔 명령을 듣지 않는다 (복제: 진짜가 받은 명령만)
  std::optional<srf_engine::msgs::Pose2D> leader_start, follower_start;  // 없으면 월드 파일의 자리
  RobotConfig leader, follower;                               // artifacts/<로봇>/configs/app.yaml
  double leader_wheel_radius = 0.033;                         // 리더 엔진이 아는 바퀴 반지름 (진짜는 0.033 — 틀린 값으로 바퀴 닳음 · 보정 오차를 흉내 낸다)
  double status_period = 0.02;                                // OpenCR 상태가 새로 오는 주기 (s). 실기 펌웨어는 0.05
  std::string record;                                         // 팔로워 App 의 녹화 파일 (비면 안 한다)
  std::string follower_name = "follower";                     // 팔로워의 App 이름 (진짜 역할 truth · 복제 twin)
  std::optional<RobotPhysics> follower_physics;               // 팔로워의 물리값 (robot/robot_physics.hpp). 없으면 srf-simulator 의 로봇 그대로
  Unmodeled unmodeled;                                        // 물리값에 없는 효과 (진짜 역할에만)
  bool lidar = true;
  srf_engine::msgs::Pose2D object{0.05, 0.0, 0.0};            // 되틀 때 집을 물체의 자리 (책상 위)
};

class Simulation {
 public:
  struct Robot {
    std::unique_ptr<srf_engine::App> app;
    HandGuidedTurtleBot* body = nullptr;  // 월드가 가진다
    std::unique_ptr<opencr_srf::simulator::SimulatedOpenCrHardware> opencr;
    std::unique_ptr<lds03_srf::simulator::SimulatedLdsHardware> lidar;
    std::unique_ptr<realsense_srf::simulator::SimulatedRealSenseHardware> camera;  // 손목
    std::unique_ptr<Engine> engine;
  };

  explicit Simulation(SimulationOptions options);
  ~Simulation();
  Simulation(const Simulation&) = delete;
  Simulation& operator=(const Simulation&) = delete;

  void step() { simulator_->runner().step_once(); }  // 0.01 s (simulator().start() 로 실시간으로 돌릴 때는 부르지 않는다)
  void run(double seconds) { for (int i = 0, n = static_cast<int>(seconds * 100.0 + 0.5); i < n; ++i) step(); }
  [[nodiscard]] double time() const { return world_.time(); }

  [[nodiscard]] const SimulationOptions& options() const { return options_; }
  [[nodiscard]] PhysicalAiWorld& world() { return world_; }
  [[nodiscard]] srf_simulator::Simulator& simulator() { return *simulator_; }
  [[nodiscard]] Robot& leader() { return leader_; }
  [[nodiscard]] Robot& follower() { return follower_; }
  [[nodiscard]] realsense_srf::simulator::SimulatedRealSenseHardware* desk_camera() { return desk_camera_.get(); }

  // 그 로봇 App 의 SetBool 서비스
  static srf_engine::msgs::SetBoolResponse set(Robot& robot, const std::string& service, bool on);

 private:
  class Stand;  // 책상 옆 카메라의 받침
  void add_robot(Robot& robot, const std::string& name, const RobotConfig& config, int port, std::uint32_t seed);

  SimulationOptions options_;
  std::shared_ptr<srf_engine::SimulatedTimeSource> time_;
  // 선언 차례 = 수명: 월드 > 로봇들 (App · 장치 · 엔진) > 시뮬레이터
  PhysicalAiWorld world_;
  Robot leader_, follower_;
  std::unique_ptr<srf_engine::Context> link_;
  std::unique_ptr<Stand> stand_;
  std::unique_ptr<realsense_srf::simulator::SimulatedRealSenseHardware> desk_camera_;
  std::unique_ptr<srf_simulator::Simulator> simulator_;
};

}  // namespace physical_ai::sim
