// rl_recycling 의 웹 Viz: 지도 · 주행 · 팔 · 드라이버 패널 + 분리수거 · 미션 · 학습 정책 · 검출 서버 (index.ts).
//   examples/recycling-ws/viz/web 에서 왔다 (VLA 화면 없음). 이 PC 에서만 열린다 — 다른 기기에도 열려면 --bind 0.0.0.0 (PIN 을 넣는다)
#include <any>
#include <cstdio>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "srf_localization_web_plugins.hpp"
#include "srf_map_web_plugins.hpp"
#include "srf_system_agent_web_plugins.hpp"
#include "srf_teleop_web_plugins.hpp"
#include "srf_tf_web_plugins.hpp"
#include "nodes/mission/mission_manager_node.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"
#include "srf_manipulation_web_plugins.hpp"
#include "srf_nav_web_plugins.hpp"
#include "lds03_srf_web_plugin.hpp"
#include "opencr_srf_web_plugin.hpp"
#include "realsense_srf_web_plugin.hpp"

namespace {

// 분리수거 탭: mission_manager 노드 (engine/nodes/mission/mission_manager_node.hpp).
//   액션 recycle/start {text} | {skill, …}  명령 문장 또는 스킬 → 액션 recycle 에 goal, 결과는 그 결과 (진행은 recycle/status · skills/status 토픽)
//   recycle/stop          그 취소: 하던 미션 (스킬 전부) 중지 · 서비스 skills/stop {skill} 그 스킬만
using RecycleClient = srf_engine::ActionClient<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String>;

// 아직이면 nullopt. mission_manager 의 결과 {ok, state: done · stopped · failed · rejected, detail | error}: 끝났거나 멈췄으면 그대로, 안 됐으면 까닭을 던진다
std::optional<srf_engine::Json> mission_end(const srf_engine::ActionResult& end) {
  if (end.status == srf_engine::GoalStatus::Accepted) return std::nullopt;
  const auto* said = std::any_cast<srf_engine::msgs::String>(&end.result);
  const auto told = said != nullptr ? srf_engine::Json::parse(said->data).value_or(srf_engine::Json()) : srf_engine::Json();
  if (told["ok"].as_bool() || told["state"].as_string() == "stopped") return told;
  throw std::runtime_error(told["error"].is_string() ? told["error"].as_string() : srf_engine::i18n::text("rl_recycling.main.no_result"));
}

void register_recycle_rpc(srf_viz::web::WebRpc& rpc, srf_engine::Context& context) {
  rl_recycling::register_recycle_action_codec();
  auto client = std::make_shared<RecycleClient>(context, "recycle");
  rpc.add_action("recycle/start", [client](const srf_engine::Json& params, const srf_viz::web::WebRpc::Feedback&) -> srf_viz::web::WebRpc::Goal {
    srf_engine::Json result = srf_engine::Json::object();
    try {
      const auto handle = client->send_goal(srf_engine::msgs::String{params["skill"].is_string() ? params.dump() : params["text"].as_string()});
      result["accepted"] = handle->status() != srf_engine::GoalStatus::Rejected;
      result["goal_id"] = handle->goal_id();
      if (result["accepted"].as_bool()) return {result, [handle] { return mission_end(handle->result(0.0)); }};
      result["error"] = srf_engine::i18n::english("rl_recycling.main.refused_another_skill_uses_the");
    } catch (const std::exception& error) {
      result["accepted"] = false;
      result["error"] = std::string("no mission: ") + error.what();
    }
    return {result, {}};
  });
  // 셀 이동 (nav_cell_planner): {x, y, yaw?} → {ok, cells, gates, waypoints, accepted?} · 미션 정책 목록 (recycle/policies)
  for (const std::string service : {"nav_cell/plan", "nav_cell/goto", "nav_cell/preview", "nav_cell/cancel", "recycle/policies", "skills/stop"}) {
    const auto pass = [&context, service](const srf_engine::Json& params) {
      try {
        const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::String>(service, srf_engine::msgs::String{params.dump()});
        return srf_engine::Json::parse(response.data).value_or(srf_engine::Json(response.data));
      } catch (const std::exception& error) {
        srf_engine::Json result = srf_engine::Json::object();
        result["ok"] = false;
        result["error"] = std::string("no ") + service + ": " + error.what();
        return result;
      }
    };
    if (service.ends_with("/cancel") || service.ends_with("/stop")) rpc.add_stop_service(service, pass);
    else rpc.add_service(service, pass);
  }
  rpc.add_action_cancel("recycle/stop", [&context](const srf_engine::Json&) {
    srf_engine::Json result = srf_engine::Json::object();
    try {
      const auto response = context.services().call<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>(
          "recycle/stop", srf_engine::msgs::TriggerRequest{});
      result["success"] = response.success;
      result["message"] = response.message;
    } catch (const std::exception& error) {
      result["success"] = false;
      result["message"] = error.what();
    }
    return result;
  });
}

}  // namespace

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  options.overlay_root = RL_RECYCLING_VIZ_WEB_ROOT;

  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) {
    return 0;
  }

  // 라이브러리 플러그인 + 이 프로젝트의 플러그인 (index.ts)
  srf_viz::web::VizWebPluginRegistry registry;
  // 지도 · TF · 로봇 모델 · odom 표시: 각 라이브러리의 viz/web (패널 없이 지도 위에 그린다)
  srf_map::viz::register_web_plugins(registry, {"map"});
  srf_tf::viz::register_web_plugins(registry, {"tf"});
  srf_localization::viz::register_web_plugins(registry, {"odometry"});
  // 주행·지도 패널 (slam · navigation · mapeditor) 은 srf-nav 의 viz/web 이 준다 (costmap · 경로 · 목표 표시도)
  srf_nav::viz::register_web_plugins(registry, {"slam"});
  srf_map::viz::register_web_plugins(registry, {"maps"});
  srf_nav::viz::register_web_plugins(registry, {"navigation"});
  srf_teleop::viz::register_web_plugins(registry, {"teleop"});
  srf_viz::web::register_web_plugins(registry, {"diagnostics", "apps"});
  srf_map::viz::register_web_plugins(registry, {"markers"});
  srf_system_agent::viz::register_web_plugins(registry, {"resources"});
  srf_nav::viz::register_web_plugins(registry, {"mapeditor"});
  // 하드웨어 드라이버 패널: 드라이버 저장소의 viz/web (플러그인이 configure() 에서 자기 www 폴더를 더한다)
  opencr_srf::viz::register_web_plugin(registry);
  lds03_srf::viz::register_web_plugin(registry);
  realsense_srf::viz::register_web_plugin(registry);
  // 손 조작은 joint_state_mux 의 teleop 칸으로. 단추 글은 configs/poses/manipulator.json 의 title
  srf_manipulation::viz::register_web_plugins(registry, {"moveit", "manipulator"},
                                              {.command_topic = "arm_joint_command_teleop",
                                               .joint_torque = true,
                                               .arm_servo = true,
                                               .pose_titles = {{"stow", srf_engine::i18n::tr_later("rl_recycling.main.stow")}, {"cruise", srf_engine::i18n::tr_later("rl_recycling.main.drive_pose")}}});
  registry.add("recycle", "Recycling", "/rl_recycling.js");
  registry.add("mission", "Mission", "/rl_recycling.js");
  registry.add("rl", "Learned policy (RL)", "/rl_recycling.js");  // 검출 서버 패널도

  // 프로젝트 플러그인이 쓰는 토픽. 코어 웹 게이트웨이는 기본 토픽만 안다.
  options.forward_topics = {  // 끝의 true: 고르지 않은 App 의 것도 (로봇과 object-detector 가 다른 App 이다)
      {"map_name", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED},
      {"recycle/status", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED, true},  // mission: 상태
      {"object_detector/status", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED, true},  // object-detector 앱: 검출 서버 /health · 모델
      // 카메라 영상 · 포인트 클라우드는 realsense-srf 웹 플러그인 (Camera 탭) 이 넘긴다
  };

  srf_engine::net::PeerNetworkOptions network;
  network.trust_known_apps = true;  // 이 viz 에 받는 App 의 목록이 있어도, 키로 확인한 로봇의 지도 · 스캔을 받는다
  network.name = "viz";  // App 이름 (viz 도 App — Apps 패널에 viz 로 보인다)
  if (!options.robot_host.empty()) network.add_server(options.robot_host, options.robot_port, options.server_public_key);
  network.secret_key = options.secret_key;
  network.relay.enabled = options.peer_port != 0;  // 다른 앱이 이 viz 를 거쳐 붙을 때만 중계
  if (options.peer_port != 0) {  // object-detector 등이 이 게이트웨이를 거쳐 로봇에 붙는다 (--peer-port, 누가 붙어도 되나: app.yaml 의 network.clients)
    network.host = "0.0.0.0";
    network.port = options.peer_port;
    network.announce = false;
  }
  srf_engine::Context::Options app_options;
  app_options.network = std::move(network);
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();     // --config: /package/… 로봇 메시
  app_options.lang = config.lang();
  config.add_tool_network(app_options.network, options.peer_port != 0, options.security);  // network 절: 보안 · 열쇠 · 받는 App 의 목록 · 붙을 서버 (명령줄이 이긴다)
  srf_engine::App app(nullptr, app_options);
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  opencr_srf::viz::add_buzzer_service(web.rpc(), app.context());
  register_recycle_rpc(web.rpc(), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
