#include <QApplication>

#include <algorithm>
#include <cstdio>
#include <memory>
#include <string>
#include <utility>

#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_viz/qt/plugins/registry.hpp"
#include "srf_viz/qt/viz.hpp"
#include "srf_viz/qt/viz_cli.hpp"
#include "lds03_srf_qt_plugin.hpp"
#include "opencr_srf_qt_plugin.hpp"
#include "realsense_srf_qt_plugin.hpp"
#include "manipulator_plugin.hpp"
#include "srf_localization_qt_plugins.hpp"
#include "srf_map_qt_plugins.hpp"
#include "srf_nav_qt_plugins.hpp"
#include "srf_system_agent_qt_plugins.hpp"
#include "srf_teleop_qt_plugins.hpp"
#include "srf_tf_qt_plugins.hpp"

#include "plugins/moveit_plugin.hpp"
#include "plugins/ai_plugin.hpp"
#include "plugins/camera_plugin.hpp"
#include "plugins/project_panel.hpp"
#include "plugins/rl_nav_plugin.hpp"

int main(int argc, char** argv) {
  QApplication application(argc, argv);

  // 프로젝트 전용 플래그. --no-moveit이 --moveit보다 우선한다.
  bool want_moveit = false;
  bool no_moveit = false;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--moveit") {
      want_moveit = true;
    } else if (argument == "--no-moveit") {
      no_moveit = true;
    }
  }

  srf_viz::qt::VizCliDefaults defaults;
  defaults.fixed_frame = "map";
  defaults.tab = "3d";
  defaults.plugins = "project_panel,slam,navigation,mapeditor,markers,map_surface,tf,odometry,moveit,rl_nav,opencr,lds03,realsense,ai,diagnostics,apps";
  defaults.usage_extra = "[--moveit|--no-moveit]";

  srf_viz::qt::VizOptions options;
  bool help = false;
  std::string error;
  if (!srf_viz::qt::parse_viz_options(argc, argv, defaults, options, help, error)) {
    std::fprintf(stderr, "[viz] %s\n", error.c_str());
    return 1;
  }
  if (help) {
    return 0;
  }

  if (no_moveit) {
    options.plugins.erase(
        std::remove(options.plugins.begin(), options.plugins.end(), "moveit"),
        options.plugins.end());
  } else if (want_moveit &&
             std::find(options.plugins.begin(), options.plugins.end(), "moveit") ==
                 options.plugins.end()) {
    options.plugins.push_back("moveit");
  }

  srf_viz::qt::VizPluginRegistry registry;
  srf_viz::qt::register_qt_plugins(registry, options.plugins);
  srf_teleop::viz::register_qt_plugins(registry, options.plugins);  // teleop (--teleop · --manual)
  srf_system_agent::viz::register_qt_plugins(registry, options.plugins);
  // 주행·지도 패널 (slam · navigation) 은 srf-nav, 팔 패널 (manipulator) 은 srf-manipulation 의 viz/qt
  srf_nav::viz::register_qt_plugins(registry, options.plugins);
  srf_map::viz::register_qt_plugins(registry, options.plugins);  // markers · map_surface
  srf_tf::viz::register_qt_plugins(registry, options.plugins);
  srf_localization::viz::register_qt_plugins(registry, options.plugins);  // odometry
  srf_manipulation::viz::register_qt_plugin(registry);
  const auto selected = [&options](const std::string& id) {
    return std::find(options.plugins.begin(), options.plugins.end(), id) != options.plugins.end();
  };
  if (selected("project_panel")) {
    registry.add("project_panel",
                 [] { return std::make_unique<srf_default_ws::viz::ProjectPanelPlugin>(); });
  }
  if (selected("moveit")) {
    registry.add("moveit", [] { return std::make_unique<srf_default_ws::viz::MoveItPlugin>(); });
  }
  if (selected("rl_nav")) {
    registry.add("rl_nav", [] { return std::make_unique<srf_default_ws::viz::RlNavPlugin>(); });
  }
  // 하드웨어 드라이버 패널: 드라이버 저장소의 viz/qt
  opencr_srf::viz::register_qt_plugin(registry);
  lds03_srf::viz::register_qt_plugin(registry);
  realsense_srf::viz::register_qt_plugin(registry);
  if (selected("ai")) {
    registry.add("ai", [] { return std::make_unique<srf_default_ws::viz::AiPlugin>(); });
  }
  if (selected("camera")) {
    registry.add("camera", [] { return std::make_unique<srf_default_ws::viz::CameraPlugin>(); });
  }

  // 원격 Viz도 별도 net::Client 대신 App+PeerNetwork를 쓴다.
  srf_engine::Context::Options app_options;
  app_options.network = srf_viz::qt::peer_network_options(options);
  if (!options.config.empty()) {
    const auto config = srf_engine::AppConfig::load(options.config);
    app_options.packages = config.packages();     // --config: URDF 메시
    config.add_network(app_options.network);      // network 절: 토큰 파일 · 붙을 서버 (명령줄의 토큰이 이긴다)
  }
  srf_engine::App app(nullptr, app_options);
  srf_viz::qt::Viz viz(app.context(), std::move(options), std::move(registry));
  if (!viz.initialize(error)) {
    std::fprintf(stderr, "[viz] %s\n", error.c_str());
    return 1;
  }
  return viz.run();
}
