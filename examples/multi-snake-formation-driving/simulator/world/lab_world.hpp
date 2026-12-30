#pragma once
// 월드 파일의 물건과 로봇 (물리), 그리고 진실 화면이 그릴 장면
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/robots/wheeled_robot.hpp"
#include "srf_simulator/world.hpp"

namespace snake_formation {

class LabWorld final : public srf_simulator::World {
 public:
  LabWorld(const srf_simulator::WorldConfig& config, bool noisy);
  // 시뮬레이션 스레드에서만
  [[nodiscard]] srf_simulator::robots::WheeledRobot& turtlebot(const std::string& name);
  void draw_as(const srf_simulator::robots::WheeledRobot& robot, std::shared_ptr<const srf_simulator::render::RobotMesh> mesh);  // 이 로봇을 URDF 의 메시로 그린다
  void draw(std::vector<srf_simulator::render::Instance>& out) const;
  // 움직이는 물건 (의자 · 책상) 을 옮긴다. id = 그린 물건의 번호. 벽과 로봇은 안 움직인다
  void move(int id, double x, double y);
  [[nodiscard]] int id_of(const std::string& name) const;  // 없으면 0

 private:
  struct Drawn {
    const srf_simulator::robots::WheeledRobot* robot;
    std::shared_ptr<const srf_simulator::render::RobotMesh> mesh;
  };
  std::vector<srf_simulator::render::Instance> still_;  // 벽 · 바닥: 한 번만 만든다
  std::set<const srf_simulator::WorldObject*> in_still_;  // 나중에 온 것 (창의 손 · 비구름) 은 안 움직이는 것이라도 여기 없다
  std::vector<Drawn> robots_;
};

}  // namespace snake_formation
