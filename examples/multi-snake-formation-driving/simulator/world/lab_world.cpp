#include "world/lab_world.hpp"

#include <stdexcept>
#include <utility>

#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_source.hpp"

namespace snake_formation {

namespace render = srf_simulator::render;

LabWorld::LabWorld(const srf_simulator::WorldConfig& config, bool noisy)
    : World(config, [noisy](const srf_simulator::RobotConfig& robot) -> std::unique_ptr<srf_simulator::SimulatorRobot> { return std::make_unique<srf_simulator::robots::WheeledRobot>(robot, noisy, 42U); }) {
  std::vector<srf_simulator::RobotVisual> visuals;
  for (const auto& object : objects())
    if (object && object->is_static) object->visuals(visuals), in_still_.insert(object.get());
  render::add_visual_instances(visuals, -1, still_);
}

srf_simulator::robots::WheeledRobot& LabWorld::turtlebot(const std::string& name) {
  auto* const robot = dynamic_cast<srf_simulator::robots::WheeledRobot*>(find(name));
  if (robot == nullptr) throw std::runtime_error("no robot with wheels: " + name);
  return *robot;
}

void LabWorld::draw_as(const srf_simulator::robots::WheeledRobot& robot, std::shared_ptr<const render::RobotMesh> mesh) { robots_.push_back({&robot, std::move(mesh)}); }

void LabWorld::draw(std::vector<render::Instance>& out) const {
  out.insert(out.end(), still_.begin(), still_.end());
  std::vector<srf_simulator::RobotVisual> visuals;
  for (std::size_t i = 0; i < objects().size(); ++i) {
    const auto& object = objects()[i];
    if (!object || in_still_.contains(object.get()) || dynamic_cast<const srf_simulator::SimulatorRobot*>(object.get()) != nullptr) continue;
    visuals.clear();
    object->visuals(visuals);
    render::add_visual_instances(visuals, object->is_static ? -1 : static_cast<int>(i) + 1, out);
  }
  for (const auto& [robot, mesh] : robots_) mesh->add_instances(*robot, robot->joint_positions(), out);
}

void LabWorld::move(int id, double x, double y) {
  if (id < 1 || static_cast<std::size_t>(id) > objects().size()) return;
  auto* const solid = dynamic_cast<srf_simulator::Solid*>(objects()[static_cast<std::size_t>(id) - 1].get());
  if (solid == nullptr || solid->is_static) return;
  auto at = solid->config().pose;
  at.x = x, at.y = y;
  solid->put(at);
}

int LabWorld::id_of(const std::string& name) const {
  for (std::size_t i = 0; i < objects().size(); ++i)
    if (objects()[i] && objects()[i]->name == name) return static_cast<int>(i) + 1;
  return 0;
}

}  // namespace snake_formation
