// The control room: a viz App that all robots connect to, with the web screen of the mission
//   snake_formation_viz_web [--map NAME] [--artifacts DIR]   the common map: artifacts/viz/maps/<NAME> (default lab). What the control room remembers is there too. The other options are those of srf-viz (--help)
#include <cstdio>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "formation_web_plugin.hpp"
#include "lds03_srf_web_plugin.hpp"
#include "nodes/control_room_node.hpp"
#include "opencr_srf_web_plugin.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/qos.hpp"
#include "srf_localization_web_plugins.hpp"
#include "srf_map/codecs.hpp"
#include "srf_map_web_plugins.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_nav_web_plugins.hpp"
#include "srf_teleop_web_plugins.hpp"
#include "srf_tf_web_plugins.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

int main(int argc, char** argv) {
  std::string map = "lab", artifacts = SNAKE_FORMATION_ARTIFACTS_DIR;
  bool server_given = false;
  std::vector<char*> rest{argv[0]};
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--map" && i + 1 < argc) {
      map = argv[++i];
      continue;
    }
    if (std::string(argv[i]) == "--artifacts" && i + 1 < argc) {
      artifacts = argv[++i];
      continue;
    }
    server_given = server_given || std::string(argv[i]) == "--server";
    rest.push_back(argv[i]);
  }
  srf_viz::web::VizWebOptions options;
  options.overlay_root = SNAKE_FORMATION_WEB_ROOT;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(static_cast<int>(rest.size()), rest.data(), options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) return 0;
  if (!server_given) options.robot_host.clear();  // the robots come to --peer-port
  options.builtin_views.clear();                  // the plugin "apps" brings the 2D and 3D views for many robots

  srf_engine::net::PeerNetworkOptions network;
  network.trust_known_apps = true;
  network.name = "viz";
  if (!options.robot_host.empty()) network.add_server(options.robot_host, options.robot_port, options.server_public_key);
  network.secret_key = options.secret_key;
  if (options.peer_port != 0) {
    network.host = "0.0.0.0";
    network.port = options.peer_port;
    network.announce = false;
    network.relay.enabled = false;  // the robots do not hear each other: the cmd_vel of one would drive another.
  }
  srf_engine::Context::Options app_options;
  app_options.name = network.name;
  app_options.network = std::move(network);
  app_options.artifacts_directory = artifacts;
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();
  app_options.lang = config.lang();
  config.add_tool_network(app_options.network, options.peer_port != 0, options.security);
  srf_nav::register_codecs();
  srf_map::register_codecs();

  try {
    snake_formation::ControlRoomNode* room = nullptr;
    srf_engine::App app(
        [&](srf_engine::Context& context) {
          std::vector<std::unique_ptr<srf_engine::Node>> nodes;
          auto node = std::make_unique<snake_formation::ControlRoomNode>(context, context.artifacts_directory() + "/maps/" + map, context.artifacts_directory() + "/configs/control_room");
          room = node.get();
          nodes.push_back(std::move(node));
          return nodes;
        },
        app_options);

    srf_viz::web::VizWebPluginRegistry registry;
    registry.add("formation", [room] { return std::make_unique<snake_formation::FormationWebPlugin>(*room); });  // the first tab
    srf_viz::web::register_web_plugins(registry, {"apps"});
    srf_map::viz::register_web_plugins(registry, {"map", "markers"});
    srf_tf::viz::register_web_plugins(registry, {"tf"});
    srf_localization::viz::register_web_plugins(registry, {"odometry"});
    srf_map::viz::register_web_plugins(registry, {"maps"});
    srf_nav::viz::register_web_plugins(registry, {"navigation"});
    srf_teleop::viz::register_web_plugins(registry, {"teleop"});
    srf_viz::web::register_web_plugins(registry, {"diagnostics"});
    opencr_srf::viz::register_web_plugin(registry);
    lds03_srf::viz::register_web_plugin(registry);
    options.forward_topics = {{"map_name", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED}};

    srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
    if (!web.initialize(error)) {
      std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
      return 1;
    }
    return web.run();
  } catch (const std::exception& failure) {
    std::fprintf(stderr, "[viz-web] %s\n", failure.what());
    return 1;
  }
}
