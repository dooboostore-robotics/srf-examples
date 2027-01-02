// 웹 화면: 팔 계획 (moveit) · 팔 상태 (manipulator) · 3D 지도 · 카메라 · 장치. 앱 (real · simulator) 에 붙는다
#include <cstdio>
#include <string>
#include <utility>

#include "opencr_srf_web_plugin.hpp"
#include "realsense_srf_web_plugin.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_manipulation_web_plugins.hpp"
#include "srf_map_web_plugins.hpp"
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
  srf_manipulation::viz::register_web_plugins(registry, {"moveit", "manipulator"}, {.command_topic = "arm_joint_command_teleop"});  // joint_state_mux 의 teleop 칸
  srf_map::viz::register_web_plugins(registry, {"map"});
  srf_tf::viz::register_web_plugins(registry, {"tf"});
  srf_viz::web::register_web_plugins(registry, {"diagnostics"});
  opencr_srf::viz::register_web_plugin(registry);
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
