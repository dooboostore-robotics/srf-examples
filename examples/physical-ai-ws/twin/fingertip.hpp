#pragma once
// 잰 관절로 그린 손끝 (몸에서 본 자리)
#include <array>
#include <filesystem>

#include "engine/robot_config.hpp"
#include "srf_simulator/render/scene_renderer.hpp"

namespace physical_ai::twin {

class Fingertip {
 public:
  Fingertip() : mesh_(read_urdf(), std::filesystem::path(PHYSICAL_AI_URDF).parent_path().string()) {}
  [[nodiscard]] std::array<double, 3> at(const std::array<double, 4>& q) const {
    const auto pose = mesh_.link_pose("end_effector_link", {}, {{"joint1", q[0]}, {"joint2", q[1]}, {"joint3", q[2]}, {"joint4", q[3]}});
    return {pose.t.x, pose.t.y, pose.t.z};
  }
  [[nodiscard]] const srf_simulator::render::RobotMesh& mesh() const { return mesh_; }

 private:
  srf_simulator::render::RobotMesh mesh_;
};

}  // namespace physical_ai::twin
