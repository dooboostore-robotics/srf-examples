#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "srf_localization_web_plugins.hpp"
#include "srf_map_web_plugins.hpp"
#include "srf_scheduler_web_plugins.hpp"
#include "srf_system_agent_web_plugins.hpp"
#include "srf_teleop_web_plugins.hpp"
#include "srf_tf_web_plugins.hpp"
#include "nodes/mission/mission_manager_node.hpp"
#include "srf_engine/action.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"
#include "srf_manipulation/codecs.hpp"
#include "srf_nav_web_plugins.hpp"
#include "lds03_srf_web_plugin.hpp"
#include "opencr_srf_web_plugin.hpp"
#include "opencr_srf/buzzer.hpp"
#include "realsense_srf_web_plugin.hpp"

#ifndef SRF_RECYCLING_WS_VIZ_WEB_ROOT
#define SRF_RECYCLING_WS_VIZ_WEB_ROOT "viz/web/www"
#endif

namespace {

using MoveClient = srf_engine::ActionClient<srf_manipulation::MoveGroupGoal,
                                       srf_manipulation::MoveGroupFeedback,
                                       srf_manipulation::MoveGroupResult>;
using MoveHandle = srf_engine::ClientGoalHandle<srf_manipulation::MoveGroupGoal,
                                           srf_manipulation::MoveGroupFeedback,
                                           srf_manipulation::MoveGroupResult>;

struct MoveState {
  explicit MoveState(srf_engine::Context& context)
      : client(std::make_shared<MoveClient>(context, srf_manipulation::MOVE_ACTION)) {}
  std::shared_ptr<MoveClient> client;
  std::shared_ptr<MoveHandle> handle;
  bool active = false;
  std::chrono::steady_clock::time_point active_since;
  std::mutex mutex;
};

void register_move_rpc(srf_viz::web::WebRpc& rpc, srf_engine::Context& context) {
  auto state = std::make_shared<MoveState>(context);
  rpc.add("moveit/send_goal",
          [state, &context](const srf_engine::Json& params,
                            const srf_viz::web::WebRpc::Notify& notify) {
            std::lock_guard<std::mutex> lock(state->mutex);
            // result 이벤트가 늦게 와도 다음 요청에서 상태를 정리한다.
            if (state->active &&
                (!state->handle || state->handle->status() != srf_engine::GoalStatus::Accepted ||
                 std::chrono::steady_clock::now() - state->active_since >
                     std::chrono::seconds(60))) {
              state->active = false;
            }
            if (state->active) {
              srf_engine::Json result = srf_engine::Json::object();
              result["accepted"] = false;
              result["error"] = "busy";
              return result;
            }
            srf_manipulation::MoveGroupGoal goal;
            goal.preset = params["preset"].as_string();
            goal.plan_only = params["plan_only"].as_bool(false);
            goal.cartesian = params["cartesian"].as_bool(true);
            const double grip_mm = params["grip"].as_double(-1.0);
            goal.grip = grip_mm < 0.0 ? -1.0 : grip_mm / 1000.0;
            goal.speed = params["speed"].as_double(1.0);
            goal.planner_id = params["planner_id"].as_string();
            goal.controller = params["controller"].as_string();
            if (goal.preset.empty()) {
              const double x = params["x"].as_double();
              const double y = params["y"].as_double();
              const double z = params["z"].as_double(0.32);
              const double pitch = params["pitch"].as_double() * 3.14159265358979323846 / 180.0;
              // joint1 축은 base_link 기준 x=-0.08. (URDF base_fixed + joint1 origin)
              const double yaw = std::atan2(y, x + 0.08);
              goal.target_pose.header = srf_engine::msgs::Header{context.now(), "base_link"};
              goal.target_pose.pose.position = {x, y, z};
              goal.target_pose.pose.orientation = srf_engine::math::from_rpy(0.0, pitch, yaw);
            }
            state->handle = state->client->send_goal(
                goal, [notify](const srf_manipulation::MoveGroupFeedback& feedback) {
                  srf_engine::Json event = srf_engine::Json::object();
                  event["progress"] = feedback.progress;
                  event["state"] = feedback.state;
                  notify("moveit/feedback", event);
                });
            srf_engine::Json result = srf_engine::Json::object();
            result["goal_id"] = state->handle->goal_id();
            result["accepted"] = state->handle->status() != srf_engine::GoalStatus::Rejected;
            state->active = state->handle->status() == srf_engine::GoalStatus::Accepted;
            state->active_since = std::chrono::steady_clock::now();
            return result;
          });

  rpc.add("moveit/cancel",
          [state](const srf_engine::Json& params, const srf_viz::web::WebRpc::Notify&) {
            std::lock_guard<std::mutex> lock(state->mutex);
            std::string goal_id = params["goal_id"].as_string();
            if (goal_id.empty() && state->handle) {
              goal_id = state->handle->goal_id();
            }
            srf_engine::Json result = srf_engine::Json::object();
            result["ok"] = !goal_id.empty() && state->client->cancel(goal_id);
            if (result["ok"].as_bool()) {
              state->active = false;
            }
            return result;
          });

  rpc.add("moveit/scrub",
          [&context](const srf_engine::Json& params, const srf_viz::web::WebRpc::Notify&) {
            const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::Bool>(
                "move_group/scrub",
                srf_engine::msgs::String{std::to_string(params["index"].as_int())});
            srf_engine::Json result = srf_engine::Json::object();
            result["ok"] = response.data;
            return result;
          });
}

void register_arm_rpc(srf_viz::web::WebRpc& rpc, srf_engine::Context& context) {
  rpc.add("arm/set_torque",
          [&context](const srf_engine::Json& params, const srf_viz::web::WebRpc::Notify&) {
            const auto response = context.services().call<srf_engine::msgs::SetBoolRequest,
                                                          srf_engine::msgs::SetBoolResponse>(
                "arm/set_torque", srf_engine::msgs::SetBoolRequest{params["on"].as_bool()});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });

  rpc.add("arm/set_torque_joints",  // {mask: "1,0,,1,"} — joint1~4 · 그리퍼 (1 켬 · 0 끔 · 빈칸 그대로)
          [&context](const srf_engine::Json& params, const srf_viz::web::WebRpc::Notify&) {
            const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>(
                "arm/set_torque_joints", srf_engine::msgs::String{params["mask"].as_string()});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });

  rpc.add("arm/stop",
          [&context](const srf_engine::Json&, const srf_viz::web::WebRpc::Notify&) {
            const auto response = context.services().call<srf_engine::msgs::TriggerRequest,
                                                          srf_engine::msgs::TriggerResponse>(
                "arm/stop", srf_engine::msgs::TriggerRequest{});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });

  rpc.add("arm/reset",
          [&context](const srf_engine::Json& params, const srf_viz::web::WebRpc::Notify&) {
            const auto response = context.services().call<srf_manipulation::ArmResetRequest,
                                                          srf_manipulation::ArmResetResponse>(
                "arm/reset",
                srf_manipulation::ArmResetRequest{params["target"].as_string("all")});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });

  rpc.add("buzzer",
          [&context](const srf_engine::Json& params, const srf_viz::web::WebRpc::Notify&) {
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

// 분리수거 탭: mission_manager 노드 (engine/nodes/mission/mission_manager_node.hpp).
//   recycle/start {text} | {skill, …}  명령 문장 또는 스킬 → action recycle 에 goal (진행·결과는 recycle/status · skills/status 토픽)
//   recycle/stop          하던 미션 (스킬 전부) 중지 · skills/stop {skill} 그 스킬만
using RecycleClient = srf_engine::ActionClient<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String>;

void register_recycle_rpc(srf_viz::web::WebRpc& rpc, srf_engine::Context& context) {
  srf_recycling_ws::register_recycle_action_codec();
  auto client = std::make_shared<RecycleClient>(context, "recycle");
  rpc.add("recycle/start", [client](const srf_engine::Json& params, const srf_viz::web::WebRpc::Notify&) {
    srf_engine::Json result = srf_engine::Json::object();
    try {
      const auto handle = client->send_goal(srf_engine::msgs::String{params["skill"].is_string() ? params.dump() : params["text"].as_string()});
      result["accepted"] = handle->status() != srf_engine::GoalStatus::Rejected;
      result["goal_id"] = handle->goal_id();
      if (!result["accepted"].as_bool()) result["error"] = "거부 — 같은 자원을 다른 스킬이 쓰는 중 (skills/status 의 rejected)";
    } catch (const std::exception& error) {
      result["accepted"] = false;
      result["error"] = std::string("mission 없음: ") + error.what();
    }
    return result;
  });
  // 셀 이동 (nav_cell_planner): {x, y, yaw?} → {ok, cells, gates, waypoints, accepted?} · 미션 정책 목록 (recycle/policies)
  for (const char* service : {"nav_cell/plan", "nav_cell/goto", "nav_cell/preview", "nav_cell/cancel", "recycle/policies", "skills/stop", "vla_pilot/model"}) {
    rpc.add(service, [&context, service](const srf_engine::Json& params, const srf_viz::web::WebRpc::Notify&) {
      try {
        const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::String>(service, srf_engine::msgs::String{params.dump()});
        return srf_engine::Json::parse(response.data).value_or(srf_engine::Json(response.data));
      } catch (const std::exception& error) {
        srf_engine::Json result = srf_engine::Json::object();
        result["ok"] = false;
        result["error"] = std::string(service) + " 없음: " + error.what();
        return result;
      }
    });
  }
  for (const char* service : {"recycle/stop"}) {
  rpc.add(service, [&context, service](const srf_engine::Json&, const srf_viz::web::WebRpc::Notify&) {
    srf_engine::Json result = srf_engine::Json::object();
    try {
      const auto response = context.services().call<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>(
          service, srf_engine::msgs::TriggerRequest{});
      result["success"] = response.success;
      result["message"] = response.message;
    } catch (const std::exception& error) {
      result["success"] = false;
      result["message"] = error.what();
    }
    return result;
  });
  }
}

}  // namespace

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  options.overlay_root = SRF_RECYCLING_WS_VIZ_WEB_ROOT;

  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) {
    return 0;
  }

  // 코어 플러그인 + srf_recycling_ws 프로젝트 플러그인.
  srf_viz::web::VizWebPluginRegistry registry;
  // 지도 · TF · 로봇 모델 · odom 표시: 각 라이브러리의 viz/web (패널 없이 지도 위에 그린다)
  srf_map::viz::register_web_plugins(registry, {"map"});
  srf_tf::viz::register_web_plugins(registry, {"tf"});
  srf_localization::viz::register_web_plugins(registry, {"odometry"});
  // 주행·지도 패널 (slam · navigation · mapeditor) 은 srf-nav 의 viz/web 이 준다 (costmap · 경로 · 목표 표시도)
  srf_nav::viz::register_web_plugins(registry, {"slam", "navigation"});
  srf_teleop::viz::register_web_plugins(registry, {"teleop"});
  srf_viz::web::register_web_plugins(registry, {"diagnostics", "apps"});
  srf_map::viz::register_web_plugins(registry, {"maps", "markers"});
  srf_scheduler::viz::register_web_plugins(registry, {"scheduler"});
  srf_system_agent::viz::register_web_plugins(registry, {"resources"});
  srf_nav::viz::register_web_plugins(registry, {"mapeditor"});
  // 하드웨어 드라이버 패널: 드라이버 저장소의 viz/web (플러그인이 configure() 에서 자기 www 폴더를 더한다)
  opencr_srf::viz::register_web_plugin(registry);
  lds03_srf::viz::register_web_plugin(registry);
  realsense_srf::viz::register_web_plugin(registry);
  registry.add("moveit", "MoveIt", "/plugins/moveit.js");
  registry.add("manipulator", "Manipulator", "/plugins/manipulator.js");
  registry.add("recycle", "분리수거", "/plugins/recycle.js");
  registry.add("mission", "미션", "/plugins/mission.js");
  registry.add("vla", "VLA", "/plugins/vla.js");

  // 프로젝트 플러그인이 쓰는 토픽. 코어 웹 게이트웨이는 기본 토픽만 안다.
  options.forward_topics = {
      {"arm_status", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"map_name", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED},
      {"moveit_status", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"moveit_state", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"moveit_target_pose", srf_engine::net::Kind::Pose, srf_engine::QOS_DEFAULT},
      {"moveit_arm", srf_engine::net::Kind::Path, srf_engine::QOS_DEFAULT},
      {"moveit_path", srf_engine::net::Kind::Path, srf_engine::QOS_DEFAULT},
      {"recycle/status", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED},  // mission: 상태
      {"object_detector/seen", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},     // 영상마다 검출 상자 · 기울기 · 3D · lock on (카메라)
      {"vla_pilot/status", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED},        // VLA 집는 중 · 마지막 결과 · 서버 /health · 요청 통계
      {"recycling/truth", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},  // 시뮬레이터 진실 판정
      // 카메라 영상 · 포인트 클라우드는 realsense-srf 웹 플러그인 (Camera 탭) 이 넘긴다
  };

  srf_engine::net::PeerNetworkOptions network;
  network.name = "viz";  // App 이름 (viz 도 App — Apps 패널에 viz 로 보인다)
  if (!options.robot_host.empty()) {
    network.add_server(options.robot_host, options.robot_port, options.server_key);
  }
  network.secret_key = options.secret_key;
  if (options.peer_port != 0) {  // 다른 srf 앱이 이 게이트웨이를 거쳐 로봇에 붙는다 (누가 붙어도 되나: app.yaml 의 network.clients)
    network.host = "0.0.0.0";
    network.port = options.peer_port;
    network.announce = false;
  }
  srf_engine::Context::Options app_options;
  app_options.network = std::move(network);
  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  app_options.packages = config.packages();     // --config: /package/… 로봇 메시
  config.add_tool_network(app_options.network, options.peer_port != 0, options.security);  // network 절: 보안 · 열쇠 · 받는 App 의 목록 · 붙을 서버 (명령줄이 이긴다)
  srf_engine::App app(nullptr, app_options);
  srf_manipulation::register_codecs();  // moveit/* · arm/reset RPC 가 로봇으로 보낸다
  opencr_srf::register_buzzer_codecs();  // buzzer RPC
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  register_move_rpc(web.rpc(), app.context());
  register_arm_rpc(web.rpc(), app.context());
  register_recycle_rpc(web.rpc(), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
