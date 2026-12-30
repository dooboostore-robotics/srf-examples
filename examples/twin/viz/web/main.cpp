// 웹 Viz: 다른 ws 와 같은 일반 뷰어다 (지도 · TF · odom · 텔레옵 · 장치 · 진단). 로봇 (real · simulator) 에 붙이면 로봇을, twin-meter 에 붙이면 다시 만드는 세상을 3D 탭에서 본다. 지침은 twin-meter 창의 일이다
#include <cstdio>
#include <string>
#include <utility>

#include "lds03_srf_web_plugin.hpp"
#include "opencr_srf_web_plugin.hpp"
#include "realsense_srf_web_plugin.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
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
  srf_nav::viz::register_web_plugins(registry, {"slam"});        // SLAM 패널: 모드 (mapping · localization)
  srf_map::viz::register_web_plugins(registry, {"maps"});
  srf_nav::viz::register_web_plugins(registry, {"navigation"});  // 지금 자리 찍기 (Initialpose Estimate) · 목표 · 경로
  srf_teleop::viz::register_web_plugins(registry, {"teleop"});
  srf_viz::web::register_web_plugins(registry, {"diagnostics"});
  opencr_srf::viz::register_web_plugin(registry);
  lds03_srf::viz::register_web_plugin(registry);
  realsense_srf::viz::register_web_plugin(registry);

  srf_engine::Context::Options app_options;
  app_options.network.name = "viz_web";
  app_options.network.trust_known_apps = true;  // 보기만 하는 App
  if (!options.robot_host.empty()) app_options.network.add_server(options.robot_host, options.robot_port, options.server_public_key);
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();  // URDF 메시 (/package/…)
  config.add_tool_network(app_options.network, false, options.security);
  srf_engine::App app(nullptr, app_options);
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
