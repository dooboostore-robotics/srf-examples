// 앱마다: engine/description/<이름>_description/urdf 의 모든 URDF 가 가리키는 메시가 package:// 로 자기 패키지를 가리키고 (혼자 선다), 그 앱의 app.yaml packages 표로 풀리고, 파일이 있나
//   복사본끼리는 달라도 된다: 앱마다 제 로봇에 맞게 고친다
#include <filesystem>
#include <fstream>
#include <sstream>

#include "srf_engine/app_config.hpp"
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
    {"examples/multi-control-ws/engine/description/multi_control_description", "examples/multi-control-ws/configs/app.yaml"},
    {"examples/recycling-ws/engine/description/srf_recycling_ws_description", "examples/recycling-ws/configs/app.yaml"},
    {"examples/multi-control-ws/engine/description/srf_recycling_ws_description", "examples/multi-control-ws/artifacts/viz/configs/app.yaml"},  // 실기 로봇 (recycling-ws 엔진)
    {"examples/physical-ai-ws/engine/description/physical_ai_description", "examples/physical-ai-ws/configs/app.yaml"},
    {"examples/twin/engine/description/twin_description", "examples/twin/configs/app.yaml"},
    {"examples/rl_recycling/engine/description/rl_recycling_description", "examples/rl_recycling/configs/app.yaml"},
    {"examples/points-map-surface/engine/description/points_map_surface_description", "examples/points-map-surface/configs/app.yaml"},
    {"examples/rgbd-slam/engine/description/rgbd_slam_description", "examples/rgbd-slam/configs/app.yaml"},
};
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
            const bool mine = uri.starts_with("package://" + fs::path(app.description).filename().string() + "/");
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
