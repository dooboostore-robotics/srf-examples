#pragma once
// 월드의 물건 + 드론 (URDF 메시) + 드론마다 LED 모듈이 내는 빛 (URDF 의 led_link 자리)
#include <memory>
#include <utility>
#include <vector>

#include "simulator/hardwares/simulated_light_hardware.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/world.hpp"

namespace swarm {
using srf_drone_swarm::Vec3;

class SwarmWorld final : public srf_simulator::World, public srf_simulator::render::SceneSource {
 public:
  using World::World;
  void draw(const srf_simulator::SimulatorRobot& body, const SimulatedLightHardware& light) { drones_.push_back({&body, &light}); }
  void draw_with(std::shared_ptr<const srf_simulator::render::RobotMesh> mesh) { mesh_ = std::move(mesh); }
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool = false) const override {
    using namespace srf_simulator::render;
    add_basic_world_instances(*this, out);
    for (const auto& [body, light] : drones_) {
      mesh_->add_instances(*body, {}, out);
      const Vec3 c = light->color().value_or(Vec3{});
      if (c[0] + c[1] + c[2] < 0.01) continue;  // 꺼져 있다: 모듈의 껍데기만 보인다
      auto glow = solid({static_cast<float>(c[0]), static_cast<float>(c[1]), static_cast<float>(c[2])});
      glow.emissive = 1.0F;
      Pose at = mesh_->link_pose("led_link", body->pose, {});
      at.t.z += body->z;
      out.push_back({bulb_, at, glow, {}});
    }
  }

 private:
  struct Drone {
    const srf_simulator::SimulatorRobot* body;
    const SimulatedLightHardware* light;
  };
  std::vector<Drone> drones_;
  std::shared_ptr<const srf_simulator::render::RobotMesh> mesh_;
  std::shared_ptr<srf_simulator::render::Mesh> bulb_ = srf_simulator::render::make_lumpy_sphere(0.09, 0.0, 1, 8, 12);
};

}  // namespace swarm
