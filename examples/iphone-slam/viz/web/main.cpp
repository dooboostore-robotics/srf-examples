// iphone-slam 의 웹 Viz: 2D · 3D 지도 · TF · SLAM · 지도 패널 · iPhone 패널 + 3D 탭의 지금 보는 점 구름 (index.ts)
#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <utility>

#include "iphone_srf_web_plugin.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/qos.hpp"
#include "srf_localization_web_plugins.hpp"
#include "srf_map_web_plugins.hpp"
#include "srf_nav_web_plugins.hpp"
#include "srf_tf_web_plugins.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

namespace {
class PhonePointsPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  PhonePointsPlugin() : VizWebPlugin({"phone_points", "iPhone points", "/iphone_slam.js"}) {}
  void configure(srf_viz::web::VizWebHost& host) override { host.add_topic({"pointcloud", srf_engine::net::Kind::PointCloud, srf_engine::QOS_SENSOR_DATA}); }
};
}  // namespace

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  options.overlay_root = IPHONE_SLAM_VIZ_WEB_ROOT;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) return 0;

  iphone_srf::viz::Iphones phones;  // --config 의 phones 에 적은 것
  srf_engine::AppConfig config;
  try {
    if (!options.config.empty()) config = srf_engine::AppConfig::load(options.config);
    if (const auto listed = config.config("phones"))
      for (const auto& [prefix, own] : listed->as_object()) phones.push_back({.prefix = prefix});
  } catch (const std::exception& problem) {
    std::fprintf(stderr, "[viz-web] %s\n", problem.what());
    return 1;
  }

  srf_viz::web::VizWebPluginRegistry registry;
  if (!phones.empty()) {  // 폰 여럿: 보기만 한다. 지도가 없다
    options.builtin_views.clear();
    iphone_srf::viz::register_web_plugin(registry, phones);
    srf_viz::web::register_web_plugins(registry, {"diagnostics"});
  } else {
    iphone_srf::viz::register_web_plugin(registry);
    srf_map::viz::register_web_plugins(registry, {"map"});
    srf_tf::viz::register_web_plugins(registry, {"tf"});
    srf_localization::viz::register_web_plugins(registry, {"odometry"});
    srf_nav::viz::register_web_plugins(registry, {"slam"});
    srf_map::viz::register_web_plugins(registry, {"maps"});
    srf_viz::web::register_web_plugins(registry, {"diagnostics"});
    registry.add("phone_points", [] { return std::make_unique<PhonePointsPlugin>(); });
  }

  srf_engine::Context::Options app_options;
  app_options.network.name = "iphone_slam_viz_web";
  app_options.network.trust_known_apps = true;
  app_options.lang = config.lang();
  if (!options.robot_host.empty()) app_options.network.add_server(options.robot_host, options.robot_port, options.server_public_key);
  srf_engine::App app(nullptr, app_options);
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
