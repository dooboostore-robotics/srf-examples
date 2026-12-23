#pragma once
// 마룻바닥 · 낮은 책상 · 집을 물체 셋 + 렌더 장면 (진실 화면 · 카메라). 두 로봇은 Simulation 이 올린다.
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robot.hpp"
#include "srf_simulator/world.hpp"

namespace physical_ai::sim {

class PhysicalAiWorld final : public srf_simulator::World, public srf_simulator::render::SceneSource {
 public:
  static constexpr double kDeskTop = 0.16;     // m — 바닥에 선 터틀봇의 팔이 닿는 높이 (라이다 0.13 보다 높아 충돌 멈춤이 본다)
  static constexpr double kDeskDepth = 0.30, kDeskWidth = 0.60;
  static constexpr double kObjectHeight = 0.07;

  // room = 벽 넷 (라이다가 볼 것). seams = 바닥 이음매: 1.5 mm 턱이 0.4 m 마다 (모델에 없는 효과)
  explicit PhysicalAiWorld(bool desk, bool room = false, bool seams = false);

  // 물체를 책상 위에 놓는다 (물리가 한 번 돈 뒤 — 시뮬레이션 스레드). target = 집을 물체의 자리, 나머지 둘은 양옆
  void place_objects(const srf_engine::msgs::Pose2D& target);
  [[nodiscard]] const srf_simulator::WorldObject* target() const { return objects_on_desk_.empty() ? nullptr : objects_on_desk_.front(); }

  void add_robot_mesh(const srf_simulator::SimulatorRobot& robot, std::shared_ptr<const srf_simulator::render::RobotMesh> mesh) { robots_.push_back({&robot, std::move(mesh)}); }
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool truth = false) const override;

 private:
  struct RobotDraw {
    const srf_simulator::SimulatorRobot* robot;
    std::shared_ptr<const srf_simulator::render::RobotMesh> mesh;
  };
  std::vector<srf_simulator::Solid*> objects_on_desk_;
  std::vector<RobotDraw> robots_;
};

}  // namespace physical_ai::sim
