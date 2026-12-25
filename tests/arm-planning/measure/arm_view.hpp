#pragma once
// 재는 도구가 같이 쓰는 것: 로봇 겉면의 점 (Body) · 손목 D435 한 장 (look)
#include <map>

#include "realsense_srf/sim/depth_model.hpp"
#include "scenes.hpp"

namespace arm_planning {

using Joints = std::array<double, 4>;

constexpr Joints kCruise{-0.0001, -0.7636, -0.0893, 1.3569};
constexpr double kVoxel = 0.01, kReach = 0.42, kShoulderX = kLink1X + 0.012, kShoulderZ = kLink1Z + 0.017 + 0.0595;

inline std::map<std::string, double> names(const Joints& q) {
  return {{"joint1", q[0]}, {"joint2", q[1]}, {"joint3", q[2]}, {"joint4", q[3]}, {"gripper_left_joint", 0.01}, {"gripper_right_joint", 0.01}};
}

inline srf_engine::msgs::Transform to_transform(const render::Pose& p) {
  const auto& r = p.r;
  srf_engine::msgs::Transform t;
  t.translation = {p.t.x, p.t.y, p.t.z};
  const double w = std::sqrt(std::max(0.0, 1.0 + r[0][0] + r[1][1] + r[2][2])) / 2.0, x = std::sqrt(std::max(0.0, 1.0 + r[0][0] - r[1][1] - r[2][2])) / 2.0;
  const double y = std::sqrt(std::max(0.0, 1.0 - r[0][0] + r[1][1] - r[2][2])) / 2.0, z = std::sqrt(std::max(0.0, 1.0 - r[0][0] - r[1][1] + r[2][2])) / 2.0;
  t.rotation = {std::copysign(x, r[2][1] - r[1][2]), std::copysign(y, r[0][2] - r[2][0]), std::copysign(z, r[1][0] - r[0][1]), w};
  return t;
}

// 로봇 겉면의 점: 메시 조각마다 제 좌표의 점 (간격 8 mm 이하), 팔 관절을 따라 움직이는 조각인지
class Body {
 public:
  explicit Body(const render::RobotMesh& mesh) : mesh_(mesh) {
    std::vector<render::Instance> a, b;
    mesh.add_instances({}, names({0, 0, 0, 0}), a), mesh.add_instances({}, names({0.7, 0.5, 0.4, 0.3}), b);
    for (std::size_t i = 0; i < a.size(); ++i) {
      moves_.push_back(std::hypot(a[i].pose.t.x - b[i].pose.t.x, a[i].pose.t.y - b[i].pose.t.y, a[i].pose.t.z - b[i].pose.t.z) > 1e-6 || std::abs(a[i].pose.r[0][0] - b[i].pose.r[0][0]) > 1e-6);
      std::map<std::array<int, 3>, render::Vec3> sparse;  // 8 mm 칸마다 하나
      for (const auto& t : a[i].mesh->positions) {
        const auto side = [&](int k) { return std::hypot(t[(k + 1) % 3].x - t[k].x, t[(k + 1) % 3].y - t[k].y, t[(k + 1) % 3].z - t[k].z); };
        const int n = 1 + static_cast<int>(std::max({side(0), side(1), side(2)}) / 0.006);
        for (int u = 0; u <= n; ++u)
          for (int v = 0; u + v <= n; ++v) {
            const double s = static_cast<double>(u) / n, r = static_cast<double>(v) / n, q = 1.0 - s - r;
            const render::Vec3 p{q * t[0].x + s * t[1].x + r * t[2].x, q * t[0].y + s * t[1].y + r * t[2].y, q * t[0].z + s * t[1].z + r * t[2].z};
            sparse.try_emplace({static_cast<int>(std::floor(p.x / 0.008)), static_cast<int>(std::floor(p.y / 0.008)), static_cast<int>(std::floor(p.z / 0.008))}, p);
          }
      }
      auto& out = points_.emplace_back();
      for (const auto& [key, p] : sparse) out.push_back(p);
    }
  }
  template <typename F>  // f(점, 팔인가) 가 false 면 그만둔다
  void each(const srf_engine::msgs::Pose2D& base, const Joints& q, bool arm_only, const F& f) const {
    std::vector<render::Instance> at;
    mesh_.add_instances(base, names(q), at);
    for (std::size_t i = 0; i < at.size(); ++i) {
      if (arm_only && !moves_[i]) continue;
      for (const auto& p : points_[i])
        if (!f(at[i].pose.apply(p))) return;
    }
  }

 private:
  const render::RobotMesh& mesh_;
  std::vector<bool> moves_;
  std::vector<std::vector<render::Vec3>> points_;
};

struct Look {
  std::vector<std::array<float, 3>> points;  // 카메라 광학 프레임
  std::vector<float> right_of;                // 점마다: 오른쪽의 제 몸 화소까지 (컬러 영상 폭의 비율, 없으면 무한대) — RealSenseNode 의 mask_shadow 보다 작으면 가려진다
  srf_engine::msgs::Transform map_from_camera;
};
inline Look look(const render::RobotMesh& robot, const realsense_srf::sim::DepthModel& model, const Scene& scene, const srf_engine::msgs::Pose2D& base, const Joints& q, std::mt19937& noise, realsense_srf::sim::HeldNoise& held) {
  render::RenderOptions options;
  options.threads = 8;
  const auto camera = realsense_srf::sim::depth_camera(model, robot.link_pose("camera_depth_optical_frame", base, names(q)));
  std::vector<render::Instance> self, all = scene.instances;
  robot.add_instances(base, names(q), self);
  all.insert(all.end(), self.begin(), self.end());
  const auto depth = realsense_srf::sim::render_depth(model, camera, all, {}, options, &noise, &held);
  auto clean = model;
  clean.min_z = 0.0, clean.stereo_shadow = false;
  const auto mine = realsense_srf::sim::render_depth(clean, camera, self, {}, options, nullptr);  // 자기 몸이 보이는 화소는 뺀다 (로봇의 몸 필터)
  Look out;
  const double width = model.depth.fx / model.color.fx * camera.width;  // 컬러 영상 폭만큼의 깊이 화소
  for (int v = 0; v < camera.height; ++v)
    for (int u = camera.width - 1, body = -1; u >= 0; --u) {
      const std::size_t at = static_cast<std::size_t>(v) * static_cast<std::size_t>(camera.width) + static_cast<std::size_t>(u);
      if (mine[at] != 0) body = u;
      if (depth[at] == 0 || mine[at] != 0) continue;
      const double z = depth[at] / 1000.0;
      out.points.push_back({static_cast<float>((u - camera.cx) / camera.fx * z), static_cast<float>((v - camera.cy) / camera.fy * z), static_cast<float>(z)});
      out.right_of.push_back(body < 0 ? std::numeric_limits<float>::infinity() : static_cast<float>((body - u) / width));
    }
  out.map_from_camera = to_transform(camera.world_from_optical);
  return out;
}

}  // namespace arm_planning
