// multi-control ws 의 Qt Viz: srf-viz Qt 뷰어 + 라이브러리 패널 (지도 · 주행 · TF · odom · 장치 · 자원).
//   App 여럿: --server HOST:PORT 를 여러 번 주면 그 App 들에 같이 붙는다 (또는 --peer-port 로 로봇이 붙어 온다). 나머지 인자는 srf-viz 가 읽는다
#include <QApplication>

#include <cstdio>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "android_srf_qt_plugin.hpp"
#include "iphone_srf_qt_plugin.hpp"
#include "lds03_srf_qt_plugin.hpp"
#include "opencr_srf_qt_plugin.hpp"
#include "picam_srf_qt_plugin.hpp"
#include "qt/fleet/fleet_plugin.hpp"
#include "realsense_srf_qt_plugin.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_localization_qt_plugins.hpp"
#include "srf_map_qt_plugins.hpp"
#include "srf_nav_qt_plugins.hpp"
#include "srf_system_agent_qt_plugins.hpp"
#include "srf_teleop_qt_plugins.hpp"
#include "srf_tf_qt_plugins.hpp"
#include "srf_viz/qt/plugins/registry.hpp"
#include "srf_viz/qt/viz.hpp"
#include "srf_viz/qt/viz_cli.hpp"
#include "srf_viz/core/i18n.hpp"

int main(int argc, char** argv) {
  QApplication application(argc, argv);

  std::vector<std::string> robots;
  std::vector<char*> rest{argv[0]};
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--server" && i + 1 < argc) robots.emplace_back(argv[++i]);
    else rest.push_back(argv[i]);
  }
  argc = static_cast<int>(rest.size());
  argv = rest.data();

  srf_viz::qt::VizCliDefaults defaults;
  defaults.fixed_frame = "map";
  defaults.tab = "2d";
  defaults.plugins = "apps,fleet,map,map_surface,markers,tf,slam,maps,navigation,teleop,diagnostics,opencr,lds03,realsense,iphone,android,picam,odometry,mapeditor,resources";
  defaults.usage_extra = srf_viz::tr("multi-control-ws.main.server_host_port_repeat_for");

  srf_viz::qt::VizOptions options;
  bool help = false;
  std::string error;
  if (!srf_viz::qt::parse_viz_options(argc, argv, defaults, options, help, error)) {
    std::fprintf(stderr, "[viz-qt] %s\n", error.c_str());
    return 1;
  }
  if (help) return 0;
  options.builtin_views = false;  // 웹처럼: Apps 탭 다음에 "2D 지도" · "3D 지도"

  srf_viz::qt::VizPluginRegistry registry;
  srf_viz::qt::register_qt_plugins(registry, options.plugins);
  registry.add("fleet", [] { return std::make_unique<multi_control::FleetPlugin>(); });
  srf_teleop::viz::register_qt_plugins(registry, options.plugins, {.max_linear = 1.0});  // 드론까지 (웹과 같다)
  srf_system_agent::viz::register_qt_plugins(registry, options.plugins);
  srf_nav::viz::register_qt_plugins(registry, options.plugins);
  srf_map::viz::register_qt_plugins(registry, options.plugins);
  srf_tf::viz::register_qt_plugins(registry, options.plugins);
  srf_localization::viz::register_qt_plugins(registry, options.plugins);
  opencr_srf::viz::register_qt_plugin(registry);
  lds03_srf::viz::register_qt_plugin(registry);
  realsense_srf::viz::register_qt_plugin(registry);
  iphone_srf::viz::register_qt_plugin(registry);
  android_srf::viz::register_qt_plugin(registry);
  picam_srf::viz::register_qt_plugin(registry);

  auto network = srf_viz::qt::peer_network_options(options);
  network.name = "viz_qt";
  network.relay.enabled = false;  // 로봇끼리 토픽을 넘기지 않는다 (viz-web 과 같다 — 한 로봇의 cmd_vel 이 다른 로봇을 몰았다)
  for (const auto& robot : robots) network.servers.emplace_back(robot.find(':') == std::string::npos ? robot + ":9000" : robot, robots.size() == 1 ? options.server_public_key : std::string());
  srf_engine::Context::Options app_options;
  app_options.network = std::move(network);
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();     // --config: 로봇 URDF 메시
  app_options.lang = config.lang();
  config.add_tool_network(app_options.network, options.peer_port != 0, options.security);  // network 절: 보안 · 열쇠 · 받는 App 의 목록 · 붙을 서버 (명령줄이 이긴다)
  srf_engine::App app(nullptr, app_options);
  srf_viz::qt::Viz viz(app.context(), std::move(options), std::move(registry));
  if (!viz.initialize(error)) {
    std::fprintf(stderr, "[viz-qt] %s\n", error.c_str());
    return 1;
  }
  return viz.run();
}
