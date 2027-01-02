// The web viewer of the app: srf-viz with the panels of the libraries it uses. Your own panels: srf-viz docs
#include <cstdio>
#include <memory>
#include <string>
#include <utility>

#include "lds03_srf_web_plugin.hpp"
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
#include "viz/web/legs_web_plugin.hpp"

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) return 0;
  options.overlay_root = CHAMELEON_VIZ_WEB_ROOT;

  srf_viz::web::VizWebPluginRegistry registry;
  srf_map::viz::register_web_plugins(registry, {"map"});
  srf_tf::viz::register_web_plugins(registry, {"tf"});
  srf_localization::viz::register_web_plugins(registry, {"odometry"});
  srf_nav::viz::register_web_plugins(registry, {"slam"});        // map building: modes, save
  srf_map::viz::register_web_plugins(registry, {"maps"});
  srf_nav::viz::register_web_plugins(registry, {"navigation"});  // where it is, goal, path
  srf_map::viz::register_web_plugins(registry, {"markers"});     // no-go and slow zones
  srf_teleop::viz::register_web_plugins(registry, {"teleop"}, {.max_linear = 0.37, .max_angular = 0.8});  // as fast as it walks, with steps of 26 cm
  srf_viz::web::register_web_plugins(registry, {"diagnostics"});
  lds03_srf::viz::register_web_plugin(registry);
  realsense_srf::viz::register_web_plugin(registry);

  srf_engine::Context::Options app_options;
  app_options.network.name = "viz_web";
  app_options.network.trust_known_apps = true;  // it only looks
  if (!options.robot_host.empty()) app_options.network.add_server(options.robot_host, options.robot_port, options.server_public_key);
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();  // URDF meshes (/package/...)
  app_options.lang = config.lang();
  config.add_tool_network(app_options.network, false, options.security);
  srf_engine::App app(nullptr, app_options);
  registry.add("legs", [&app] { return std::make_unique<chameleon::LegsWebPlugin>(app.context(), chameleon::BodyLimits{}); });  // as far as the walk controller goes
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
