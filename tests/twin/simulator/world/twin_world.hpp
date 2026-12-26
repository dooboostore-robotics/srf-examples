#pragma once
// 월드 파일의 물건 + 로봇 하나. 진실 화면과 시뮬 카메라가 같은 장면을 그린다
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robots/wheeled_robot.hpp"
#include "srf_simulator/world.hpp"

namespace twin_test {

class TwinWorld final : public srf_simulator::World, public srf_simulator::render::SceneSource {
 public:
  using World::World;
  void draw(const srf_simulator::robots::WheeledRobot& robot, std::shared_ptr<const srf_simulator::render::RobotMesh> mesh) { robot_ = &robot, mesh_ = std::move(mesh); }
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool = false) const override {
    srf_simulator::render::add_basic_world_instances(*this, out);
    if (robot_ == nullptr) return;
    const std::size_t first = out.size();
    mesh_->add_instances(robot_->pose, robot_->joint_positions(), out);
    const auto lift = lifted();
    for (std::size_t i = first; i < out.size(); ++i) out[i].pose = lift * out[i].pose, out[i].id = robot_id();
  }
  // 카메라 렌즈: 바닥에서의 자리와 보는 쪽, 그리고 높이
  [[nodiscard]] std::pair<srf_engine::msgs::Pose2D, double> lens(const std::string& link) const {
    const auto at = lifted() * mesh_->link_pose(link, robot_->pose, robot_->joint_positions());
    const auto ahead = at.rotate({0.0, 0.0, 1.0});
    return {{at.t.x, at.t.y, std::atan2(ahead.y, ahead.x)}, at.t.z};
  }

 private:
  [[nodiscard]] srf_simulator::render::Pose lifted() const {  // 바로 선 로봇에서 들리고 기운 지금의 몸으로
    using srf_simulator::render::Pose;
    const auto [roll, pitch] = robot_->base_tilt();
    const auto level = Pose::rpy({robot_->pose.x, robot_->pose.y, 0.0}, {0.0, 0.0, robot_->pose.theta});
    return Pose::translation(0.0, 0.0, robot_->base_height()) * level * Pose::rpy({0.0, 0.0, 0.0}, {roll, pitch, 0.0}) * level.inverse();
  }
  [[nodiscard]] int robot_id() const {  // 화면에서 집는 번호: objects() 의 순번 + 1 (add_basic_world_instances 와 같다)
    for (std::size_t i = 0; i < objects().size(); ++i)
      if (objects()[i].get() == robot_) return static_cast<int>(i) + 1;
    return 0;
  }
  const srf_simulator::robots::WheeledRobot* robot_ = nullptr;
  std::shared_ptr<const srf_simulator::render::RobotMesh> mesh_;
};

}  // namespace twin_test
