// Qt 화면: 팔 계획 (moveit) · 팔 상태 (manipulator) · 3D 지도 · 카메라 · 장치. 앱 (real · simulator) 에 붙는다. 인자는 srf-viz 가 읽는다
#include <QApplication>

#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "opencr_srf_qt_plugin.hpp"
#include "realsense_srf_qt_plugin.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_manipulation_qt_plugins.hpp"
#include "srf_map_qt_plugins.hpp"
#include "srf_tf_qt_plugins.hpp"
#include "srf_viz/qt/plugins/registry.hpp"
#include "srf_viz/qt/viz.hpp"
#include "srf_viz/qt/viz_cli.hpp"

int main(int argc, char** argv) {
  QApplication application(argc, argv);

  std::vector<std::string> servers;
  std::vector<char*> rest{argv[0]};
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--server" && i + 1 < argc) servers.emplace_back(argv[++i]);
    else rest.push_back(argv[i]);
  }
  argc = static_cast<int>(rest.size());
  argv = rest.data();

  srf_viz::qt::VizCliDefaults defaults;
  defaults.fixed_frame = "map";
  defaults.tab = "3d";
  defaults.plugins = "map,map_surface,moveit,manipulator,tf,opencr,realsense,diagnostics,apps";

  srf_viz::qt::VizOptions options;
  bool help = false;
  std::string error;
  if (!srf_viz::qt::parse_viz_options(argc, argv, defaults, options, help, error)) {
    std::fprintf(stderr, "[viz-qt] %s\n", error.c_str());
    return 1;
  }
  if (help) return 0;

  srf_viz::qt::VizPluginRegistry registry;
  srf_viz::qt::register_qt_plugins(registry, options.plugins);
  srf_manipulation::viz::register_qt_plugins(registry, options.plugins);
  srf_map::viz::register_qt_plugins(registry, options.plugins);
  srf_tf::viz::register_qt_plugins(registry, options.plugins);
  opencr_srf::viz::register_qt_plugin(registry);
  realsense_srf::viz::register_qt_plugin(registry);

  auto network = srf_viz::qt::peer_network_options(options);
  network.name = "viz_qt";
  network.relay.enabled = false;
  for (const auto& server : servers) network.servers.emplace_back(server.find(':') == std::string::npos ? server + ":9000" : server, servers.size() == 1 ? options.server_public_key : std::string());
  srf_engine::Context::Options app_options;
  app_options.network = std::move(network);
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();     // --config: 로봇 URDF 메시
  config.add_tool_network(app_options.network, options.peer_port != 0, options.security);  // network 절: 보안 · 열쇠 · 받는 App 의 목록 · 붙을 서버 (명령줄이 이긴다)
  srf_engine::App app(nullptr, app_options);
  srf_viz::qt::Viz viz(app.context(), std::move(options), std::move(registry));
  if (!viz.initialize(error)) {
    std::fprintf(stderr, "[viz-qt] %s\n", error.c_str());
    return 1;
  }
  return viz.run();
}
