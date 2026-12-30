#pragma once
// 시뮬레이터: 월드 하나에 월드 파일의 로봇들. 로봇마다 App 하나, 시계는 모두 시뮬레이션의 것
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "robots/turtlebot.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/simulator.hpp"
#include "world/lab_world.hpp"

namespace snake_formation {

struct SimulationOptions {
  std::string world;      // 월드 파일
  std::string artifacts;  // 로봇 App 의 파일은 그 아래 <로봇 이름>/
  std::string server;     // 통제실 host:port ("" = 붙지 않는다)
  std::uint16_t port = 9000;  // 첫 로봇의 문. 다음 로봇은 하나씩 크다
  double speed = 1.0;     // 배속
  bool noisy = true;
};

class Simulation {
 public:
  Simulation(const SimulationOptions& options, const srf_engine::AppConfig& config, std::optional<bool> security);
  ~Simulation();
  Simulation(const Simulation&) = delete;
  Simulation& operator=(const Simulation&) = delete;

  void start();
  // 진실 화면. Ctrl+끌기로 의자 · 책상을 옮긴다 (지도에 없는 장애물). 창보다 오래 산다
  [[nodiscard]] srf_simulator::SharedScene& scene() { return scene_; }
  [[nodiscard]] srf_simulator::Simulator& simulator() { return simulator_; }
  [[nodiscard]] srf_engine::Node& node() { return robots_.front()->node(); }

 private:
  void step();  // 시뮬레이션 스레드, 100 Hz
  void draw();

  srf_simulator::WorldConfig config_;
  LabWorld world_;
  std::vector<std::unique_ptr<Turtlebot>> robots_;
  srf_simulator::Simulator simulator_;
  srf_simulator::SharedScene scene_;
  double speed_;
  int steps_ = 0;
};

}  // namespace snake_formation
