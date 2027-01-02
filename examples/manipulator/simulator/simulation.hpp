#pragma once
// 월드 하나에 팔 하나와 그 App: 실기와 같은 Engine 에 시뮬 장치를 넣는다. 시뮬레이터 (main.cpp) · 시험 (tests/) · 견주기 (tools/) · twin 이 같이 쓴다
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>

#include "engine/engine.hpp"
#include "opencr_srf/simulator/hardware/simulated_opencr_hardware.hpp"
#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"
#include "simulator/world/bench_world.hpp"
#include "srf_engine/app.hpp"
#include "srf_simulator/config/physics_config.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/simulator.hpp"

namespace manipulator::sim {

struct SimulationOptions {
  std::string config;                       // configs/app.yaml (절대 경로)
  std::string world;                        // 비면 configs/simulator/worlds/bench.yaml
  std::optional<std::uint32_t> world_seed;  // 월드 파일의 seed 를 이긴다 (one_of 의 모양 · 자리)
  std::string name;                         // App 이름. 비면 월드 파일의 로봇 이름
  std::string host;                         // 비면 네트워크 없이
  int port = 9000;
  std::string artifacts = "artifacts";
  bool noisy = true, camera = true;
  std::uint32_t seed = 42;                                         // 잡음
  std::optional<srf_simulator::PhysicsConfig> physics;             // 물성 (twin 이 잰 것): 월드 파일의 값을 덮는다
  std::string record;                                              // 비면 녹화 없이. 팔의 명령 · 관절 · 토크를 담는 mcap (twin)
};

class Simulation {
 public:
  explicit Simulation(SimulationOptions options);
  ~Simulation();
  Simulation(const Simulation&) = delete;
  Simulation& operator=(const Simulation&) = delete;

  void start();       // 물리를 실시간으로 돌리고 엔진을 켠다
  void start_quiet();  // 엔진만 켠다: 물리는 step() 으로 부르는 쪽이 한 걸음 (10 ms) 씩 돌린다 (twin 의 되틀기)
  void step();

  [[nodiscard]] srf_engine::App& app() { return *app_; }
  [[nodiscard]] BenchWorld& world() { return *world_; }
  [[nodiscard]] srf_simulator::Simulator& simulator() { return *simulator_; }
  [[nodiscard]] srf_simulator::robots::ArmRobot& arm() { return *arm_; }
  [[nodiscard]] realsense_srf::simulator::SimulatedRealSenseHardware* camera() { return camera_.get(); }
  // 참값: 지난번 부른 뒤로 팔이 닿은 물건 ("link5>box_front"). 엔진은 모른다
  [[nodiscard]] std::set<std::string> take_touched();

 private:
  void watch_contacts();

  // 선언 차례 = 수명: 월드 > App · 장치 > 시뮬레이터 > 엔진
  std::unique_ptr<BenchWorld> world_;
  srf_simulator::robots::ArmRobot* arm_ = nullptr;  // 월드가 가진다
  std::unique_ptr<srf_engine::App> app_;
  std::unique_ptr<opencr_srf::simulator::SimulatedOpenCrHardware> opencr_;
  std::unique_ptr<realsense_srf::simulator::SimulatedRealSenseHardware> camera_;
  std::unique_ptr<srf_simulator::Simulator> simulator_;
  std::unique_ptr<Engine> engine_;
  std::mutex mutex_;
  std::set<std::string> touched_;
  int arm_root_ = -1;  // 팔의 뿌리 몸 (물리 엔진의 번호)
};

}  // namespace manipulator::sim
