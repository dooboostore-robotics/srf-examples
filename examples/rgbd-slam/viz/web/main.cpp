// rgbd-slam ws 의 웹 Viz: 지도 · TF · SLAM 패널 · 지도 패널 (저장 · 불러오기) · 텔레옵 + 3D 지도 (map_surface) · 카메라 (컬러 영상 · 포인트 클라우드).
//   map_surface 는 3D 탭에 색 점으로 그린다 (srf-map 의 Map 플러그인 — map/surface/)
#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "iphone_srf_web_plugin.hpp"
#include "realsense_srf_web_plugin.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/qos.hpp"
#include "srf_localization_web_plugins.hpp"
#include "srf_map_web_plugins.hpp"
#include "srf_nav_web_plugins.hpp"
#include "srf_teleop_web_plugins.hpp"
#include "srf_tf_web_plugins.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

namespace {
// 테스트 패널 (HandheldPlugin.ts): 실기 (rgbd_slam_real) 의 시작 · 끝 서비스를 부른다. 시뮬레이터에는 그 서비스가 없다 — --handheld 일 때만 붙인다
class HandheldWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  HandheldWebPlugin() : VizWebPlugin({"handheld", "SLAM Test", "/rgbd_slam.js"}) {}
  void configure(srf_viz::web::VizWebHost& host) override {
    host.add_topic({"handheld/session", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED});
    host.add_topic({"handheld/rates", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT});
    host.add_topic({"handheld/phone_align", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED});
    for (const std::string service : {"handheld/start", "handheld/stop"})
      host.rpc().add_service(service, [&context = host.context(), service](const srf_engine::Json&) {
        auto out = srf_engine::Json::object();
        try {
          const auto reply = context.services().call<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>(service, srf_engine::msgs::TriggerRequest{});
          out["ok"] = reply.success;
        } catch (const std::exception& error) {
          out["error"] = error.what();
        }
        return out;
      });
  }
};
}  // namespace

int main(int argc, char** argv) {
  // --handheld: 실기 손 카메라의 시작 · 끝 패널. 나머지 인자는 srf-viz 가 읽는다
  bool handheld = false;
  std::vector<char*> rest;
  for (int i = 0; i < argc; ++i) {
    if (std::string(argv[i]) == "--handheld") handheld = true;
    else rest.push_back(argv[i]);
  }
  argc = static_cast<int>(rest.size());
  argv = rest.data();
  srf_viz::web::VizWebOptions options;
  options.overlay_root = RGBD_SLAM_VIZ_WEB_ROOT;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) return 0;

  srf_viz::web::VizWebPluginRegistry registry;
  if (handheld) registry.add("handheld", [] { return std::make_unique<HandheldWebPlugin>(); });
  iphone_srf::viz::register_web_plugin(registry);  // 카메라에 묶은 폰 (rgbd_slam_real --phone · 시뮬레이터 --phone iphone)
  srf_map::viz::register_web_plugins(registry, {"map"});
  srf_tf::viz::register_web_plugins(registry, {"tf"});
  srf_localization::viz::register_web_plugins(registry, {"odometry"});
  srf_nav::viz::register_web_plugins(registry, {"slam"});  // SLAM 패널: 모드 (mapping · localization). 지도 저장 · 불러오기는 "maps"
  srf_map::viz::register_web_plugins(registry, {"maps"});
  srf_teleop::viz::register_web_plugins(registry, {"teleop"}, {.max_linear = 1.0});
  srf_viz::web::register_web_plugins(registry, {"diagnostics"});
  realsense_srf::viz::register_web_plugin(registry);  // RealSense Camera 탭: 컬러 영상 · 지금 보는 포인트 클라우드

  srf_engine::net::PeerNetworkOptions network;
  network.trust_known_apps = true;  // 보기만 하는 App: 이 viz 에 받는 App 의 목록이 있어도, 키로 확인한 로봇의 지도 · 스캔을 받는다
  network.name = "rgbd_slam_viz_web";
  if (!options.robot_host.empty()) network.add_server(options.robot_host, options.robot_port, options.server_public_key);
  srf_engine::Context::Options app_options;
  app_options.network = std::move(network);
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();     // --config: URDF 메시 (/package/…)
  app_options.lang = config.lang();
  config.add_tool_network(app_options.network, false, options.security);  // network 절: 보안 · 열쇠 · 받는 App 의 목록 · 붙을 서버 (명령줄이 이긴다)
  srf_engine::App app(nullptr, app_options);
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
