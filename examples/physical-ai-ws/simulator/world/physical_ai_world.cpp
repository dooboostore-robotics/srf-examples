#include "world/physical_ai_world.hpp"

#include <utility>

#include "srf_engine/app_config.hpp"

namespace physical_ai::sim {

using srf_engine::msgs::Pose2D;

srf_simulator::Packages packages() { return srf_simulator::with_simulator_package(srf_engine::AppConfig::load(std::string(PHYSICAL_AI_CONFIGS_DIR) + "/app.yaml").packages()); }

std::unique_ptr<HandGuidedTurtleBot> turtlebot(const std::string& name, const Pose2D& start, std::uint32_t seed) {
  const std::string file = std::string(PHYSICAL_AI_CONFIGS_DIR) + "/robots/turtlebot";
  const auto known = packages();
  auto body = srf_simulator::ObjectConfig::load(file + ".yaml", known);
  auto robot = srf_simulator::RobotConfig::load(file + "_robot.yaml", known, body.urdf);
  body.name = robot.name = robot.object = name;
  body.pose.x = start.x, body.pose.y = start.y, body.pose.yaw = start.theta;
  return std::make_unique<HandGuidedTurtleBot>(body, robot, false, seed);
}

PhysicalAiWorld::PhysicalAiWorld(const srf_simulator::WorldConfig& config, const srf_simulator::World::MakeRobot& make_robot) : World(config, make_robot), desk_(find("desk")) {
  for (const char* name : {"target", "left", "right"})
    if (auto* object = dynamic_cast<srf_simulator::Solid*>(find(name))) objects_on_desk_.push_back(object);
  if (desk_ != nullptr && objects_on_desk_.size() != 3) throw std::runtime_error(config.path + ": 책상 (desk) 이 있으면 target · left · right 도 있어야 한다");
}

void PhysicalAiWorld::place_objects(const Pose2D& target) {
  if (desk_ == nullptr) return;
  const double side[] = {0.0, 0.13, -0.13};
  for (std::size_t i = 0; i < objects_on_desk_.size(); ++i) objects_on_desk_[i]->move_to({target.x + (i > 0 ? 0.03 : 0.0), target.y + side[i], target.theta}, desk_->height);
}

void PhysicalAiWorld::add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool) const {
  srf_simulator::render::add_basic_world_instances(*this, out);
  for (const auto& draw : robots_) draw.mesh->add_instances(draw.robot->pose, draw.robot->state().joints, out);
}

}  // namespace physical_ai::sim
