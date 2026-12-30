#pragma once
// 로봇 한 대의 노드들: 바퀴 · IMU (OpenCR) 와 2D 라이다 (LDS-03) 를 받아 위치추정과 주행 (Nav2 짜임) 을 띄운다. 진짜 장치든 시뮬레이터의 장치든 같은 노드가 돈다
//   편대에 관한 것 (번호 · 순서 · 충전소 · 간격) 은 여기 없다: 통제실 (viz/) 이 정하고, 로봇은 받은 목표 (navigate_to_pose) 까지 스스로 간다
//   cmd_vel_teleop · cmd_vel_nav → twist_mux → velocity_smoother → collision_monitor → cmd_vel → diff_drive_controller → 바퀴
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"

namespace opencr_srf {
class OpenCrBaseHardware;
}
namespace lds03_srf {
class LdsBaseHardware;
}

namespace snake_formation {

struct EngineOptions {
  std::string robot_description;  // URDF 본문
  std::string maps_directory;
  double wheel_radius = 0.033, wheel_separation = 0.288;  // m
};

class Engine {
 public:
  Engine(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, lds03_srf::LdsBaseHardware& lidar, const EngineOptions& options);
  ~Engine();
  Engine(const Engine&) = delete;
  Engine& operator=(const Engine&) = delete;

  bool start();  // 장치를 돌린다
  void stop();

 private:
  using Params = std::map<std::string, srf_engine::ParamValue>;
  template <class NodeT, class... Args>
  NodeT& add(Args&&... args);
  void add_hardware(const EngineOptions& options);
  void add_velocity();
  void add_localization(const EngineOptions& options);
  void add_navigation();

  srf_engine::Context& context_;
  opencr_srf::OpenCrBaseHardware& opencr_;
  lds03_srf::LdsBaseHardware& lidar_;
  std::vector<std::unique_ptr<srf_engine::Node>> nodes_;
  bool started_ = false;
};

}  // namespace snake_formation
