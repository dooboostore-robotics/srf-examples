// points-map-surface ws 의 웹 Viz: 지도 · TF · 로봇 · odom · SLAM · 지도 (저장) 패널 · Navigation (목표 찍기 · 경로 · costmap) · 텔레옵 + 3D 지도 (map_surface).
//   map_surface 는 3D 탭에 색 점으로 그린다 (srf-map 의 Map 플러그인 — map/surface/)
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "lds03_srf_web_plugin.hpp"
#include "opencr_srf_web_plugin.hpp"
#include "realsense_srf_web_plugin.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/qos.hpp"
#include "srf_localization_web_plugins.hpp"
#include "srf_map_web_plugins.hpp"
#include "srf_nav_web_plugins.hpp"
#include "srf_teleop_web_plugins.hpp"
#include "srf_tf_web_plugins.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) return 0;

  srf_viz::web::VizWebPluginRegistry registry;
  srf_map::viz::register_web_plugins(registry, {"map"});
  srf_tf::viz::register_web_plugins(registry, {"tf"});
  srf_localization::viz::register_web_plugins(registry, {"odometry"});
  srf_nav::viz::register_web_plugins(registry, {"slam"});
  srf_map::viz::register_web_plugins(registry, {"maps"});
  srf_nav::viz::register_web_plugins(registry, {"navigation"});  // Navigation 탭: 지도 클릭으로 목표 · 경로 (plan · local_plan) · global / local costmap 표시
  srf_teleop::viz::register_web_plugins(registry, {"teleop"}, {.max_linear = 1.0});  // 드론까지. 바퀴 로봇은 제 한계 (0.26 m/s) 까지만 낸다
  srf_viz::web::register_web_plugins(registry, {"diagnostics"});
  opencr_srf::viz::register_web_plugin(registry);  // 하드웨어 드라이버 패널 (recycling-ws 와 같다)
  lds03_srf::viz::register_web_plugin(registry);
  realsense_srf::viz::register_web_plugin(registry);  // RealSense Camera 탭: 컬러 영상 · 지금 보는 포인트 클라우드

  srf_engine::net::PeerNetworkOptions network;
  network.trust_known_apps = true;  // 보기만 하는 App: 이 viz 에 받는 App 의 목록이 있어도, 키로 확인한 로봇의 지도 · 스캔을 받는다
  network.name = "points_map_surface_viz_web";
  if (!options.robot_host.empty()) network.add_server(options.robot_host, options.robot_port, options.server_public_key);
  srf_engine::Context::Options app_options;
  app_options.network = std::move(network);
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();     // --config: URDF 메시 (/package/…)
  config.add_tool_network(app_options.network, false, options.security);  // network 절: 보안 · 열쇠 · 받는 App 의 목록 · 붙을 서버 (명령줄이 이긴다)
  srf_engine::App app(nullptr, app_options);
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
