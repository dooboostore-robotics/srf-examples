#include "world/physical_ai_world.hpp"

#include "srf_simulator/config/world_config.hpp"

namespace physical_ai::sim {

namespace {
using srf_engine::msgs::Pose2D;
using srf_simulator::Color;
using srf_simulator::SolidShape;
}  // namespace

PhysicalAiWorld::PhysicalAiWorld(bool desk, bool room, bool seams) {
  enable_physics();
  auto floor = srf_simulator::ObjectConfig::load("package://srf_simulator/objects/floor.yaml", srf_simulator::with_simulator_package({}));
  floor.parts.front().second.a = 3.0, floor.parts.front().second.b = 2.5;  // 6 × 5 m
  add(std::make_unique<srf_simulator::Solid>(floor), Pose2D{0.0, 0.6, 0.0});
  if (room) {
    constexpr double x0 = -2.2, x1 = 2.0, y0 = -1.6, y1 = 1.9, half = 0.03;
    add_wall({(x0 + x1) / 2, y0, (x1 - x0) / 2, half}), add_wall({(x0 + x1) / 2, y1, (x1 - x0) / 2, half});
    add_wall({x0, (y0 + y1) / 2, half, (y1 - y0) / 2}), add_wall({x1, (y0 + y1) / 2, half, (y1 - y0) / 2});
  }
  if (seams)
    for (int i = 0; i < 10; ++i)
      add(std::make_unique<srf_simulator::Solid>(std::vector<srf_simulator::SolidPart>{srf_simulator::box(0, 0, 0.004, 1.5, 0.0, 0.0015, {0.35, 0.25, 0.18})}, 0.0), Pose2D{-2.0 + 0.4 * i, 0.1, 0.12});  // 살짝 비스듬해 두 바퀴가 따로 넘는다
  if (!desk) return;
  add(std::make_unique<srf_simulator::Solid>(std::vector<srf_simulator::SolidPart>{srf_simulator::box(0, 0, kDeskDepth / 2, kDeskWidth / 2, 0.0, kDeskTop, {0.86, 0.80, 0.70}).with({"wood", 0.6, 0.2})}, 0.0),
      Pose2D{kDeskDepth / 2, 0.0, 0.0});  // 앞 모서리가 x = 0
  const auto object = [this](SolidShape shape, double half, Color color) {
    auto solid = std::make_unique<srf_simulator::Solid>(shape, half, half, kObjectHeight, 0.04, color);
    solid->graspable = true;
    objects_on_desk_.push_back(static_cast<srf_simulator::Solid*>(add(std::move(solid), Pose2D{1.5, 0.5 * static_cast<double>(objects_on_desk_.size()), 0.0})));  // 처음에는 바닥 구석 (place_objects 가 올린다)
  };
  object(SolidShape::Box, 0.015, {0.85, 0.15, 0.12});
  object(SolidShape::Cylinder, 0.016, {0.10, 0.35, 0.85});
  object(SolidShape::Box, 0.015, {0.95, 0.75, 0.10});
}

void PhysicalAiWorld::place_objects(const Pose2D& target) {
  const double side[] = {0.0, 0.13, -0.13};
  for (std::size_t i = 0; i < objects_on_desk_.size(); ++i) objects_on_desk_[i]->move_to({target.x + (i > 0 ? 0.03 : 0.0), target.y + side[i], target.theta}, kDeskTop);
}

void PhysicalAiWorld::add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool) const {
  srf_simulator::render::add_basic_world_instances(*this, out);
  for (const auto& draw : robots_) draw.mesh->add_instances(draw.robot->pose, draw.robot->state().joints, out);
}

}  // namespace physical_ai::sim
