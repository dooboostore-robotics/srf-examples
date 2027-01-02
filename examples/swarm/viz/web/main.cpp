// 떼의 조종 화면: srf-viz + 떼 플러그인 하나 (front/*.ts → artifacts/viz/web/swarm.js)
#include <cstdio>
#include <memory>
#include <string>
#include <utility>

#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_tf_web_plugins.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

namespace {
class SwarmWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  SwarmWebPlugin() : VizWebPlugin({"swarm", srf_engine::i18n::english("swarm.main.swarm"), "/swarm.js"}) {}
  void configure(srf_viz::web::VizWebHost& host) override {
    // 모든 조장에게서 (true): 고르지 않은 조장도 살아 있는지 알아야 "STOP ALL" 이 간다
    host.add_topic({"swarm/command", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT, true});
    host.add_topic({"swarm/preview", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT, true});
    host.add_topic({"swarm/events", srf_engine::net::Kind::String, srf_engine::QOS_KEEP_ALL, true});
    host.add_topic({"swarm/plans", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED, true});
  }
};
}  // namespace

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) return 0;
  options.overlay_root = SWARM_VIZ_WEB_ROOT;
  options.robot_host.clear();  // 붙을 조장은 --config 의 servers 에 있다
  options.builtin_views.clear();

  srf_viz::web::VizWebPluginRegistry registry;
  registry.add("swarm", [] { return std::make_unique<SwarmWebPlugin>(); });
  srf_viz::web::register_web_plugins(registry, {"apps"});
  srf_tf::viz::register_web_plugins(registry, {"tf"});  // 2D · 3D 지도에 드론의 몸

  srf_engine::Context::Options app_options;
  app_options.name = app_options.network.name = "swarm_viz";
  app_options.network.trust_known_apps = true;  // 두 조장과 주고받는다
  app_options.network.secret_key = options.secret_key;
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();  // URDF 메시
  app_options.lang = config.lang();
  config.add_tool_network(app_options.network, false, options.security);
  srf_engine::App app(nullptr, app_options);
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
