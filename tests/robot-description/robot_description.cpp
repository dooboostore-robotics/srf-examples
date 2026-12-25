// 앱마다: engine/description/<이름>_description/urdf 의 모든 URDF 가 가리키는 메시가 package:// 로 자기 패키지를 가리키고 (혼자 선다), 그 앱의 app.yaml packages 표로 풀리고, 파일이 있나
//   그리고 recycling-ws 의 로봇 (pak · pa23) 을 흉내 내는 앱들의 팔 로봇이 원본과 같은 몸인가 (링크 · 관절 · 충돌 · 한계 · 메시 내용 · 손목 카메라 자리)
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "srf_engine/app_config.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/urdf.hpp"
#include "test_framework.hpp"

namespace fs = std::filesystem;

namespace {
struct App {
  std::string description;  // <이름>_description 폴더
  std::string config;       // viz 가 --config 로 받는 app.yaml
};
const App kApps[] = {
    {"examples/default-ws/engine/description/default_ws_description", "examples/default-ws/configs/app.yaml"},
    {"examples/multi-control-ws/engine/description/multi_control_description", "examples/multi-control-ws/artifacts/viz/configs/app.yaml"},
    {"examples/recycling-ws/engine/description/srf_recycling_ws_description", "examples/recycling-ws/configs/app.yaml"},
    {"examples/recycling-ws/engine/description/srf_recycling_ws_description", "examples/physical-ai-ws/artifacts/viz/configs/app.yaml"},  // 같은 로봇
    {"tests/rl_recycling/engine/description/rl_recycling_description", "tests/rl_recycling/configs/app.yaml"},
    {"tests/points-map-surface/engine/description/points_map_surface_description", "tests/points-map-surface/configs/app.yaml"},
    {"tests/rgbd-slam/engine/description/rgbd_slam_description", "tests/rgbd-slam/configs/app.yaml"},
};

std::string read_file(const fs::path& path) {
  std::stringstream text;
  text << std::ifstream(path, std::ios::binary).rdbuf();
  return text.str();
}

bool near(const std::array<double, 3>& a, const std::array<double, 3>& b) {
  return std::equal(a.begin(), a.end(), b.begin(), [](double x, double y) { return std::abs(x - y) < 1e-9; });
}

// 부모 → 자식 사슬의 고정 변환 (link5 → camera_*_optical_frame)
srf_engine::msgs::Transform fixed_transform(const srf_engine::UrdfRobot& robot, const std::string& parent, std::string child) {
  srf_engine::msgs::Transform out;
  out.rotation = srf_engine::math::from_rpy(0, 0, 0);
  while (child != parent) {
    const auto joint = std::find_if(robot.joints.begin(), robot.joints.end(), [&](const auto& j) { return j.child == child; });
    if (joint == robot.joints.end() || joint->type != "fixed") throw std::runtime_error(parent + " → " + child + ": 고정 관절로 이어지지 않는다");
    srf_engine::msgs::Transform step;
    step.translation.x = joint->xyz[0], step.translation.y = joint->xyz[1], step.translation.z = joint->xyz[2];
    step.rotation = srf_engine::math::from_rpy(joint->rpy[0], joint->rpy[1], joint->rpy[2]);
    out = srf_engine::math::compose(step, out);
    child = joint->parent;
  }
  return out;
}
}  // namespace

SRF_TEST(every_mesh_in_a_robot_description_is_found_through_the_app_packages) {
  const fs::path root = SRF_EXAMPLES_ROOT;
  for (const auto& app : kApps) {
    const auto packages = srf_engine::AppConfig::load((root / app.config).string()).packages();
    int urdfs = 0;
    for (const auto& entry : fs::directory_iterator(root / app.description / "urdf")) {
      if (entry.path().extension() != ".urdf") continue;
      ++urdfs;
      std::stringstream text;
      text << std::ifstream(entry.path()).rdbuf();
      for (const auto& link : srf_engine::parse_urdf(text.str()).links) {
        for (const auto* geometries : {&link.visuals, &link.collisions}) {
          for (const auto& item : *geometries) {
            if (item.geometry.type != srf_engine::UrdfGeometryType::Mesh) continue;
            const auto& uri = item.geometry.filename;
            const auto path = srf_engine::resolve_package_uri(packages, uri);
            // shortcut: recycling-ws 원본만 순정 부품을 srf-simulator 의 패키지로 가리킨다, 원본도 사본을 품으면 이 예외를 지운다
            const std::string own = fs::path(app.description).filename().string();
            const bool mine = uri.starts_with("package://" + own + "/") || (own == "srf_recycling_ws_description" && uri.starts_with("package://"));
            const bool found = mine && path && fs::is_regular_file(*path);
            if (!found) std::fprintf(stderr, "%s · %s · %s: %s\n", app.config.c_str(), entry.path().filename().c_str(), link.name.c_str(), uri.c_str());
            CHECK(found);
          }
        }
      }
    }
    CHECK(urdfs > 0);
  }
}

SRF_TEST(copies_of_the_recycling_ws_robot_have_the_same_body) {
  using srf_engine::AppConfig;
  const fs::path root = SRF_EXAMPLES_ROOT;
  const App original{"examples/recycling-ws/engine/description/srf_recycling_ws_description", "examples/recycling-ws/configs/app.yaml"};
  const auto robot_of = [&](const App& app) { return srf_engine::parse_urdf(read_file(root / app.description / "urdf/turtlebot3_manipulation.urdf")); };
  const auto want = robot_of(original);
  const auto want_packages = AppConfig::load((root / original.config).string()).packages();
  for (const std::string name : {"rl_recycling", "multi_control", "points_map_surface"}) {
    const App& app = *std::find_if(std::begin(kApps), std::end(kApps), [&](const App& a) { return a.description.ends_with("/" + name + "_description"); });
    const auto got = robot_of(app);
    const auto packages = AppConfig::load((root / app.config).string()).packages();
    int differences = 0;
    const auto same = [&](bool ok, const std::string& what) {
      if (!ok) std::fprintf(stderr, "%s: %s 이 recycling-ws 와 다르다\n", name.c_str(), what.c_str()), ++differences;
    };
    same(got.links.size() == want.links.size() && got.joints.size() == want.joints.size(), "링크 · 관절 수");
    for (const auto& link : want.links) {
      const auto* mine = got.find_link(link.name);
      same(mine != nullptr, link.name);
      if (mine == nullptr) continue;
      const auto shapes = [&](const std::vector<srf_engine::UrdfVisual>& a, const std::vector<srf_engine::UrdfVisual>& b) {
        return std::equal(a.begin(), a.end(), b.begin(), b.end(), [&](const auto& x, const auto& y) {
          const auto &g = x.geometry, &h = y.geometry;
          if (g.type != h.type || !near(x.xyz, y.xyz) || !near(x.rpy, y.rpy) || !near(g.size, h.size) || !near(g.scale, h.scale) || g.radius != h.radius || g.length != h.length) return false;
          if (g.type != srf_engine::UrdfGeometryType::Mesh) return true;
          const auto p = srf_engine::resolve_package_uri(want_packages, g.filename), q = srf_engine::resolve_package_uri(packages, h.filename);
          return p && q && fs::is_regular_file(*p) && read_file(*p) == read_file(*q);
        });
      };
      same(shapes(link.visuals, mine->visuals), link.name + " visual");
      same(shapes(link.collisions, mine->collisions), link.name + " collision");
    }
    for (const auto& joint : want.joints) {
      const auto mine = std::find_if(got.joints.begin(), got.joints.end(), [&](const auto& j) { return j.name == joint.name; });
      same(mine != got.joints.end() && mine->type == joint.type && mine->parent == joint.parent && mine->child == joint.child && near(mine->xyz, joint.xyz) && near(mine->rpy, joint.rpy) &&
               near(mine->axis, joint.axis) && mine->lower == joint.lower && mine->upper == joint.upper && mine->velocity == joint.velocity, joint.name);
    }
    const auto srdf = [&](const App& a) { return read_file(root / a.description / "srdf/turtlebot3_manipulation.srdf"); };
    same(!srdf(original).empty() && srdf(original) == srdf(app), "srdf");
    if (differences == 0) {
      for (const std::string optical : {"camera_color_optical_frame", "camera_depth_optical_frame"}) {
        const auto a = fixed_transform(want, "link5", optical), b = fixed_transform(got, "link5", optical);
        CHECK(std::abs(a.translation.x - b.translation.x) + std::abs(a.translation.y - b.translation.y) + std::abs(a.translation.z - b.translation.z) < 1e-9);
        const auto turn = srf_engine::math::multiply(srf_engine::math::conjugate(a.rotation), b.rotation);
        CHECK(std::abs(std::abs(turn.w) - 1.0) < 1e-9);
        // 앞 (+Z) 이 link5 앞에서 30° 아래
        const auto forward = srf_engine::math::rotate(b.rotation, {0, 0, 1});
        CHECK(std::abs(std::atan2(-forward.z, forward.x) - 0.5236) < 1e-3);
      }
    }
    CHECK(differences == 0);
  }
}
