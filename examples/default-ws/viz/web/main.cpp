#include <cstdio>
#include <memory>
#include <string>
#include <utility>

#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"
#include "srf_localization_web_plugins.hpp"
#include "srf_map_web_plugins.hpp"
#include "srf_manipulation_web_plugins.hpp"
#include "srf_nav_web_plugins.hpp"
#include "srf_teleop_web_plugins.hpp"
#include "srf_tf_web_plugins.hpp"
#include "lds03_srf_web_plugin.hpp"
#include "opencr_srf_web_plugin.hpp"
#include "opencr_srf/buzzer.hpp"
#include "realsense_srf_web_plugin.hpp"

#ifndef SRF_DEFAULT_WS_VIZ_WEB_ROOT
#define SRF_DEFAULT_WS_VIZ_WEB_ROOT "viz/web/www"
#endif

namespace {

// 부저 (host.beep) 는 OpenCR 의 것이라 앱이 붙인다. 팔 RPC (moveit/* · arm/*) 는 srf-manipulation 의 viz/web
void register_buzzer_rpc(srf_viz::web::WebRpc& rpc, srf_engine::Context& context) {
  rpc.add_service("buzzer",
          [&context](const srf_engine::Json& params) {
            opencr_srf::BuzzerRequest request;
            request.frequency = static_cast<std::int32_t>(params["frequency"].as_int(2000));
            request.duration = static_cast<std::int32_t>(params["duration"].as_int(150));
            const auto response = context.services().call<opencr_srf::BuzzerRequest,
                                                          opencr_srf::BuzzerResponse>(
                "buzzer", request);
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });
}

void register_llm_rpc(srf_viz::web::WebRpc& rpc, srf_engine::Context& context) {
  rpc.add_service("llm/command",
          [&context](const srf_engine::Json& params) {
            srf_engine::Json result = srf_engine::Json::object();
            try {
              const auto response = context.services().call<srf_engine::msgs::String,
                                                            srf_engine::msgs::String>(
                  "llm/command", srf_engine::msgs::String{params["text"].as_string()});
              result["raw"] = response.data;
            } catch (const std::exception& error) {
              result["accepted"] = false;
              result["error"] = error.what();
            }
            return result;
          });
}

}  // namespace

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  options.overlay_root = SRF_DEFAULT_WS_VIZ_WEB_ROOT;

  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) {
    return 0;
  }

  // 코어 플러그인 + srf_default_ws 프로젝트 플러그인.
  srf_viz::web::VizWebPluginRegistry registry;
  // 지도 · TF · 로봇 모델 · odom 표시: 각 라이브러리의 viz/web (패널 없이 지도 위에 그린다)
  srf_map::viz::register_web_plugins(registry, {"map"});
  srf_tf::viz::register_web_plugins(registry, {"tf"});
  srf_localization::viz::register_web_plugins(registry, {"odometry"});
  // 주행·지도 패널 (slam · navigation) 은 srf-nav 의 viz/web 이 준다 (costmap · 경로 · 목표 표시도)
  srf_nav::viz::register_web_plugins(registry, {"slam"});
  srf_map::viz::register_web_plugins(registry, {"maps"});
  srf_nav::viz::register_web_plugins(registry, {"navigation"});
  srf_teleop::viz::register_web_plugins(registry, {"teleop"});
  srf_viz::web::register_web_plugins(registry, {"diagnostics", "apps"});
  srf_map::viz::register_web_plugins(registry, {"markers"});
  // 하드웨어 드라이버 패널: 드라이버 저장소의 viz/web (플러그인이 configure() 에서 자기 www 폴더를 더한다)
  opencr_srf::viz::register_web_plugin(registry);
  lds03_srf::viz::register_web_plugin(registry);
  realsense_srf::viz::register_web_plugin(registry);
  srf_manipulation::viz::register_web_plugins(registry, {"moveit"});
  registry.add("rl_nav", "RL Nav", "/plugins/rl_nav.js");
  srf_manipulation::viz::register_web_plugins(registry, {"manipulator"}, {.command_topic = "arm_joint_command_teleop"});  // joint_state_mux 의 teleop 칸
  registry.add("camera", "Camera", "/plugins/camera.js");
  registry.add("ai", "AI", "/plugins/ai.js");

  // 프로젝트 플러그인이 쓰는 토픽. 코어 웹 게이트웨이는 기본 토픽만 안다.
  options.forward_topics = {
      {"map_name", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED},
      {"rl_nav_status", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED},
      {"rl_nav_model_list", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED},
      {"llm/status", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"vlm/status", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"vla/status", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"pick/status", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"nav/status", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"sim_graspable", srf_engine::net::Kind::Path, srf_engine::QOS_DEFAULT},
      {"grasp_info", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"ai_info", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED},
      {"robot_context", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"camera/color/image_raw", srf_engine::net::Kind::Image, srf_engine::QOS_SENSOR_DATA},
      {"camera/depth/image_rect_raw", srf_engine::net::Kind::Image, srf_engine::QOS_SENSOR_DATA},
  };

  srf_engine::net::PeerNetworkOptions network;
  network.trust_known_apps = true;  // 보기만 하는 App: 이 viz 에 받는 App 의 목록이 있어도, 키로 확인한 로봇의 지도 · 스캔을 받는다
  network.name = "viz";  // App 이름 (viz 도 App — Apps 패널에 viz 로 보인다)
  if (!options.robot_host.empty()) {
    network.add_server(options.robot_host, options.robot_port, options.server_public_key);
  }
  network.secret_key = options.secret_key;
  srf_engine::Context::Options app_options;
  app_options.network = std::move(network);
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();     // --config: URDF 메시 (/package/…)
  app_options.lang = config.lang();
  config.add_tool_network(app_options.network, false, options.security);  // network 절: 보안 · 열쇠 · 받는 App 의 목록 · 붙을 서버 (명령줄이 이긴다)
  srf_engine::App app(nullptr, app_options);
  opencr_srf::register_buzzer_codecs();  // buzzer RPC
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  register_buzzer_rpc(web.rpc(), app.context());
  register_llm_rpc(web.rpc(), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
