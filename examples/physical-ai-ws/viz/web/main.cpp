// 웹 Viz: 두 로봇 (3D 맵) · 카메라 · 텔레옵 · 진단. 있는 플러그인만 쓴다. 로봇이 이 PC 의 --peer-port 로 붙어 온다 (multi-control-ws 와 같다)
#include <cstdio>
#include <string>
#include <utility>

#include "lds03_srf_web_plugin.hpp"
#include "opencr_srf_web_plugin.hpp"
#include "realsense_srf_web_plugin.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_localization_web_plugins.hpp"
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
  options.robot_host.clear();      // 로봇에 먼저 붙지 않는다
  options.builtin_views.clear();   // 코어의 2D · 3D 는 로봇 한 대용 — Apps 플러그인이 "2D 맵" · "3D 맵" 을 등록한다

  srf_engine::Context::Options app_options;
  app_options.name = app_options.network.name = "viz";
  app_options.network.trust_known_apps = true;
  app_options.network.secret_key = options.secret_key;
  app_options.network.host = "0.0.0.0";
  app_options.network.port = options.peer_port;
  app_options.network.announce = false;
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();
  config.add_tool_network(app_options.network, true, options.security);
  srf_engine::App app(nullptr, app_options);

  srf_viz::web::VizWebPluginRegistry registry;
  srf_viz::web::register_web_plugins(registry, {"apps"});
  srf_tf::viz::register_web_plugins(registry, {"tf"});
  srf_localization::viz::register_web_plugins(registry, {"odometry"});
  srf_teleop::viz::register_web_plugins(registry, {"teleop"});
  srf_viz::web::register_web_plugins(registry, {"diagnostics"});
  opencr_srf::viz::register_web_plugin(registry);
  lds03_srf::viz::register_web_plugin(registry);
  realsense_srf::viz::register_web_plugin(registry);

  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
