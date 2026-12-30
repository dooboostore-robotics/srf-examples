#pragma once
// 월드 파일의 물건 + 팔 하나. 진실 화면과 시뮬 카메라가 같은 장면을 그린다
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/world.hpp"

namespace manipulator {

class BenchWorld final : public srf_simulator::World, public srf_simulator::render::SceneSource {
 public:
  using World::World;
  void draw(const srf_simulator::robots::ArmRobot& body, std::shared_ptr<const srf_simulator::render::RobotMesh> mesh) { body_ = &body, mesh_ = std::move(mesh); }
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool = false) const override {
    srf_simulator::render::add_basic_world_instances(*this, out);
    if (body_ == nullptr) return;
    const std::size_t first = out.size();
    mesh_->add_instances(*body_, body_->joint_positions(), out);
    for (std::size_t i = first; i < out.size(); ++i) out[i].id = body_id();
  }

 private:
  [[nodiscard]] int body_id() const {  // 화면에서 집는 번호: objects() 의 순번 + 1
    for (std::size_t i = 0; i < objects().size(); ++i)
      if (objects()[i].get() == body_) return static_cast<int>(i) + 1;
    return 0;
  }
  const srf_simulator::robots::ArmRobot* body_ = nullptr;
  std::shared_ptr<const srf_simulator::render::RobotMesh> mesh_;
};

}  // namespace manipulator
