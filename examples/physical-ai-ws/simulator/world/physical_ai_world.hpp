#pragma once
// 월드 파일 (configs/simulator/worlds: 마룻바닥 · 낮은 책상 · 집을 물체 셋 · 두 로봇) + 렌더 장면 (진실 화면 · 카메라)
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "robots/hand_guided_turtlebot.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robot.hpp"
#include "srf_simulator/world.hpp"

namespace physical_ai::sim {

// configs/app.yaml 의 표 + srf_simulator
srf_simulator::Paths paths();

// configs/simulator/robots 의 로봇 하나를 start 에 (월드 파일이 없는 세상 — 녹화로 만든 지도 — 에 넣을 때). 몸은 진실만, 잡음은 장치가 넣는다
std::unique_ptr<HandGuidedTurtleBot> turtlebot(const std::string& name, const srf_engine::msgs::Pose2D& start, std::uint32_t seed);

class PhysicalAiWorld final : public srf_simulator::World, public srf_simulator::render::SceneSource {
 public:
  static constexpr double kDeskTop = 0.16;  // m — 사람 손의 대본 (operator.cpp) 이 아는 책상 높이. 월드 파일의 desk 와 같아야 집는다

  PhysicalAiWorld(const srf_simulator::WorldConfig& config, const srf_simulator::World::MakeRobot& make_robot);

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
  srf_simulator::WorldObject* desk_ = nullptr;           // 월드 파일의 desk (없으면 책상 없는 판)
  std::vector<srf_simulator::Solid*> objects_on_desk_;  // target · left · right
  std::vector<RobotDraw> robots_;
};

}  // namespace physical_ai::sim
