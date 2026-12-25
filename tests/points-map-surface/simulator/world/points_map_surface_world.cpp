#include "world/points_map_surface_world.hpp"

#include <algorithm>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_source.hpp"

namespace points_map_surface::sim {

PointsMapSurfaceWorld::PointsMapSurfaceWorld(const WorldProfile& profile)
    : World(srf_simulator::WorldConfig::load("package://srf_simulator/worlds/" + std::string(profile.name == "room" ? "brick-room" : profile.name) + ".yaml", srf_simulator::with_simulator_package({}))),
      profile_(profile), balloon_(dynamic_cast<srf_simulator::Solid*>(find("hot_air_balloon"))) {
  // 움직이지 않는 물체의 모양은 한 번만 만든다 (움직이는 것 · 로봇은 매 장면마다)
  std::vector<srf_simulator::RobotVisual> visuals;
  for (std::size_t i = 0; i < objects().size(); ++i) {
    const auto& object = objects()[i];
    if (!object || !object->is_static || object.get() == balloon_) continue;
    visuals.clear();
    object->visuals(visuals);
    render::add_visual_instances(visuals, -1, static_instances_);
  }
}

void PointsMapSurfaceWorld::move_balloon(std::optional<double> x, std::optional<double> y, std::optional<double> z) {
  if (balloon_ == nullptr) return;
  // 1.6 m 밑으로는 바구니가 땅에 닿는다
  auto at = balloon_->config().pose;
  at.x = x.value_or(at.x), at.y = y.value_or(at.y), at.z = std::max(1.6, z.value_or(at.z));
  balloon_->put(at);
}

int PointsMapSurfaceWorld::balloon_id() const {
  for (std::size_t i = 0; i < objects().size(); ++i) {
    if (objects()[i].get() == balloon_) return static_cast<int>(i) + 1;  // add_basic_world_instances 와 같은 번호
  }
  return -1;
}

void PointsMapSurfaceWorld::add_robot_mesh(const srf_simulator::SimulatorRobot& robot, std::shared_ptr<const render::RobotMesh> mesh,
                                       std::function<std::map<std::string, double>()> joints) {
  robots_.push_back({&robot, std::move(mesh), std::move(joints)});
}

void PointsMapSurfaceWorld::add_render_instances(std::vector<render::Instance>& out, bool) const {
  out.insert(out.end(), static_instances_.begin(), static_instances_.end());
  // 움직이는 물체 (열기구 · 로봇 제외 — 로봇은 아래에서 URDF 메시로 그린다)
  std::vector<srf_simulator::RobotVisual> visuals;
  for (std::size_t i = 0; i < objects().size(); ++i) {
    const auto& object = objects()[i];
    if (!object || (object->is_static && object.get() != balloon_) || dynamic_cast<const srf_simulator::SimulatorRobot*>(object.get()) != nullptr) continue;
    visuals.clear();
    object->visuals(visuals);
    render::add_visual_instances(visuals, static_cast<int>(i) + 1, out);
  }
  // 로봇들: 카메라 시뮬은 자기 로봇을 한 번 더 그린다 (같은 자리 같은 메시 — 겹쳐도 그림은 같다).
  // ponytail: 자기 몸이 두 번 그려진다 (삼각형 수만큼 렌더가 더 든다) — 무거워지면 SceneSource 에 "뺄 로봇" 을 넘긴다
  for (const auto& draw : robots_) {
    const render::Pose lift = render::Pose::translation(0.0, 0.0, draw.robot->z);  // 드론: 떠 있는 높이
    const std::size_t begin = out.size();
    draw.mesh->add_instances(draw.robot->pose, draw.joints(), out);
    for (std::size_t i = begin; i < out.size(); ++i) out[i].pose = lift * out[i].pose;
  }
}

}  // namespace points_map_surface::sim
