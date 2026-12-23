#include "world/physical_ai_world.hpp"

#include "srf_simulator/objects/parquet_floor/parquet_floor.hpp"

namespace physical_ai::sim {

namespace {
using srf_engine::msgs::Pose2D;
using srf_simulator::Color;
using srf_simulator::SolidShape;
}  // namespace

PhysicalAiWorld::PhysicalAiWorld(bool desk) {
  enable_physics();
  add(std::make_unique<srf_simulator::ParquetFloor>(6.0, 5.0, 1), Pose2D{0.0, 0.6, 0.0});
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
