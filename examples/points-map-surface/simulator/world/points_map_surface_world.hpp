#pragma once
// 이 ws 의 월드: 월드 파일 (configs/simulator/worlds: srf-simulator 가 주는 월드 + 로봇들) + 렌더 장면 (render::SceneSource).
//   장면 = 월드의 물체들 (add_basic_world_instances: 물체마다 visuals) + 올린 로봇들 (URDF 메시, 지금 관절값 · 높이).
//   카메라 시뮬 (realsense-srf/simulator) 과 진실 화면이 이 같은 장면을 그린다 — 로봇끼리 서로의 카메라에 보인다.
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robot.hpp"
#include "srf_simulator/world.hpp"
#include "world/world_profile.hpp"

namespace points_map_surface::sim {

namespace render = srf_simulator::render;

class PointsMapSurfaceWorld final : public srf_simulator::World, public render::SceneSource {
 public:
  PointsMapSurfaceWorld(const srf_simulator::WorldConfig& config, const WorldProfile& profile, const MakeRobot& make_robot);  // 월드 파일의 물건과 로봇 (물리 켬)
  [[nodiscard]] const WorldProfile& profile() const { return profile_; }

  // 열기구 (town): 자리 (x, y) · 높이 (z, 풍선 가운데) 를 바꾼다 — 시뮬레이션 스레드에서 부른다 (runner().post). 없는 값은 그대로
  void move_balloon(std::optional<double> x, std::optional<double> y, std::optional<double> z);
  // 진실 화면에서 집는 번호 (열기구의 물체 번호 = 월드 물체 순번 + 1). 열기구가 없는 월드면 -1
  [[nodiscard]] int balloon_id() const;

  // 장면에 그릴 로봇 (몸 · URDF 메시 · 관절값). 월드가 로봇을 가지지는 않는다 (월드 파일로 만든 그 로봇)
  void add_robot_mesh(const srf_simulator::SimulatorRobot& robot, std::shared_ptr<const render::RobotMesh> mesh,
                      std::function<std::map<std::string, double>()> joints);

  // 시뮬레이션 스레드: 월드 모양 + 열기구 + 로봇들
  void add_render_instances(std::vector<render::Instance>& out, bool truth = false) const override;

 private:
  struct RobotDraw {
    const srf_simulator::SimulatorRobot* robot;
    std::shared_ptr<const render::RobotMesh> mesh;
    std::function<std::map<std::string, double>()> joints;
  };
  WorldProfile profile_;
  srf_simulator::Solid* balloon_ = nullptr;
  std::vector<render::Instance> static_instances_;  // 움직이지 않는 물체 (한 번 만들어 둔다)
  std::vector<RobotDraw> robots_;
};

}  // namespace points_map_surface::sim
