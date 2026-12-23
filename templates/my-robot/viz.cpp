// my_robot_viz: the web viewer with driving. Like srf-viz's own srf_viz_web, plus the teleop panel and W/A/S/D keys of srf-teleop.
#include <cstdio>
#include <string>
#include <utility>

#include "srf_engine/app.hpp"
#include "srf_teleop_web_plugins.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }
  if (help) return 0;

  srf_viz::web::VizWebPluginRegistry registry;
  srf_teleop::viz::register_web_plugins(registry, {"teleop"});
  srf_viz::web::register_web_plugins(registry, {"diagnostics", "apps"});

  srf_engine::net::PeerNetworkOptions network;
  network.name = "my_robot_viz";
  network.receive_from_known_apps = true;
  network.relay = false;
  network.add_server(options.robot_host, options.robot_port, options.token);
  srf_engine::App app(nullptr, network);
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }
  return web.run();
}
