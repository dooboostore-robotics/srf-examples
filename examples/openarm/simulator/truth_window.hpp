#pragma once
// 진실 화면: 물리 속의 팔이 정말 있는 자리를 그린다 (웹 화면은 로봇이 보낸 값을 그린다). 드래그: 돌리기 · 오른쪽 드래그: 옮기기 · 휠: 확대
#include "srf_engine/node.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/simulator.hpp"

namespace openarm::simulator {

// 시뮬레이터를 돌리기 전에 만들고, 멈춘 뒤에 없앤다: 시뮬레이션 스레드가 그릴 것을 여기에 넣는다. QApplication 이 있어야 한다
class TruthWindow {
 public:
  TruthWindow(srf_simulator::Simulator& simulator, srf_engine::Context& context, const srf_simulator::robots::ArmRobot& robot, const srf_simulator::ObjectConfig& look);  // look: 로봇의 모양 (urdf · packages)
  void show();

 private:
  srf_engine::Node node_;
  srf_simulator::render::RobotMesh mesh_;
  srf_simulator::SharedScene scene_;
  srf_simulator::SceneWindow window_;
};

}  // namespace openarm::simulator
