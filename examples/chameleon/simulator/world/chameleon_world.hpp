#pragma once
// The objects of the world file plus the chameleon: what the truth window draws
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robots/wheeled_robot.hpp"
#include "srf_simulator/world.hpp"

namespace chameleon {

class ChameleonWorld final : public srf_simulator::World, public srf_simulator::render::SceneSource {
 public:
  using World::World;
  void draw(const srf_simulator::robots::WheeledRobot& body, std::shared_ptr<const srf_simulator::render::RobotMesh> mesh) { body_ = &body, mesh_ = std::move(mesh); }
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool = false) const override {
    srf_simulator::render::add_basic_world_instances(*this, out);
    if (body_ == nullptr) return;
    const std::size_t first = out.size();
    mesh_->add_instances(*body_, body_->joint_positions(), out);
    const auto lift = lifted();
    for (std::size_t i = first; i < out.size(); ++i) out[i].pose = lift * out[i].pose, out[i].id = body_id();
  }

 private:
  [[nodiscard]] srf_simulator::render::Pose lifted() const {  // from the upright body to the lifted and tilted one of now
    using srf_simulator::render::Pose;
    const auto [roll, pitch] = body_->base_tilt();
    const auto level = Pose::rpy({body_->pose.x, body_->pose.y, 0.0}, {0.0, 0.0, body_->pose.theta});
    return Pose::translation(0.0, 0.0, body_->base_height()) * level * Pose::rpy({0.0, 0.0, 0.0}, {roll, pitch, 0.0}) * level.inverse();
  }
  [[nodiscard]] int body_id() const {  // the number picked in the window: place in objects() + 1, as in add_basic_world_instances
    for (std::size_t i = 0; i < objects().size(); ++i)
      if (objects()[i].get() == body_) return static_cast<int>(i) + 1;
    return 0;
  }
  const srf_simulator::robots::WheeledRobot* body_ = nullptr;
  std::shared_ptr<const srf_simulator::render::RobotMesh> mesh_;
};

}  // namespace chameleon
