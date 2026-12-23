#pragma once
// 센서로 만든 3D 지도 (surface.ply) 가 그대로 시뮬의 세상이 된다. 카메라 · 라이다에는 본 면이 보이고, 부딪히는 것은 본 면을 칸으로 묶은 상자다.
//   채운 면 (구멍을 짐작으로 메운 것) 은 진실 화면에만 옅게 그린다. 못 본 곳은 비어 있다
#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robot.hpp"
#include "srf_simulator/world.hpp"

namespace physical_ai::twin {

struct MapBox {  // 월드 축에 나란한 상자 (m)
  std::array<double, 3> low{}, high{};
};

// 면 → 부딪히는 상자. 높이는 그 자리 바닥 (0.2 m 칸마다 위를 보는 면의 높이) 에서 잰다: 지도의 바닥은 몇 cm 출렁인다
//   한 칸 (cell) 아래는 바닥으로 보고 빼고, 그 바로 위 한 칸뿐인 기둥도 뺀다 → 두 칸 (10 cm) 보다 낮은 물건에는 안 부딪힌다
std::vector<MapBox> collision_boxes(std::span<const std::array<float, 3>> positions, std::span<const std::array<std::uint32_t, 3>> triangles, double cell = 0.05, double top = 1.0);

class MapWorld final : public srf_simulator::World, public srf_simulator::render::SceneSource {
 public:
  explicit MapWorld(const std::string& ply);  // 못 읽거나 본 면이 없으면 std::runtime_error

  [[nodiscard]] const std::vector<MapBox>& boxes() const { return boxes_; }
  void add_robot_mesh(const srf_simulator::SimulatorRobot& robot, std::shared_ptr<const srf_simulator::render::RobotMesh> mesh) { robots_.push_back({&robot, std::move(mesh)}); }
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool truth = false) const override;

 private:
  struct RobotDraw {
    const srf_simulator::SimulatorRobot* robot;
    std::shared_ptr<const srf_simulator::render::RobotMesh> mesh;
  };
  std::vector<MapBox> boxes_;
  std::vector<srf_simulator::render::Instance> seen_, filled_;
  std::vector<RobotDraw> robots_;
};

}  // namespace physical_ai::twin
