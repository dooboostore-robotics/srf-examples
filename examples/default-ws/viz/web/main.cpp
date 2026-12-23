#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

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
#include "srf_localization_web_plugins.hpp"
#include "srf_map_web_plugins.hpp"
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

void register_llm_rpc(srf_viz::web::WebRpc& rpc, srf_engine::Context& context) {
  rpc.add("llm/command",
          [&context](const srf_engine::Json& params, const srf_viz::web::WebRpc::Notify&) {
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
  srf_nav::viz::register_web_plugins(registry, {"slam", "navigation"});
  srf_teleop::viz::register_web_plugins(registry, {"teleop"});
  srf_viz::web::register_web_plugins(registry, {"diagnostics", "apps"});
  srf_map::viz::register_web_plugins(registry, {"markers"});
  // 하드웨어 드라이버 패널: 드라이버 저장소의 viz/web (플러그인이 configure() 에서 자기 www 폴더를 더한다)
  opencr_srf::viz::register_web_plugin(registry);
  lds03_srf::viz::register_web_plugin(registry);
  realsense_srf::viz::register_web_plugin(registry);
  registry.add("moveit", "MoveIt", "/plugins/moveit.js");
  registry.add("rl_nav", "RL Nav", "/plugins/rl_nav.js");
  registry.add("manipulator", "Manipulator", "/plugins/manipulator.js");
  registry.add("camera", "Camera", "/plugins/camera.js");
  registry.add("ai", "AI", "/plugins/ai.js");

  // 프로젝트 플러그인이 쓰는 토픽. 코어 웹 게이트웨이는 기본 토픽만 안다.
  options.forward_topics = {
      {"arm_status", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"map_name", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED},
      {"moveit_status", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"moveit_state", srf_engine::net::Kind::String, srf_engine::QOS_DEFAULT},
      {"moveit_target_pose", srf_engine::net::Kind::Pose, srf_engine::QOS_DEFAULT},
      {"moveit_arm", srf_engine::net::Kind::Path, srf_engine::QOS_DEFAULT},
      {"moveit_path", srf_engine::net::Kind::Path, srf_engine::QOS_DEFAULT},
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
  network.receive_from_known_apps = true;  // 보기만 하는 App: 이 viz 에 토큰이 있어도, 토큰을 아는 로봇의 지도 · 스캔을 받는다
  network.name = "viz";  // App 이름 (viz 도 App — Apps 패널에 viz 로 보인다)
  if (!options.robot_host.empty()) {
    network.add_server(options.robot_host, options.robot_port, options.token);
  }
  network.token = options.peer_token;
  srf_engine::Context::Options app_options;
  app_options.network = std::move(network);
  if (!options.config.empty()) {
    const auto config = srf_engine::AppConfig::load(options.config);
    app_options.packages = config.packages();     // --config: URDF 메시 (/package/…)
    config.add_network(app_options.network);      // network 절: 토큰 파일 · 붙을 서버 (명령줄의 토큰이 이긴다)
  }
  srf_engine::App app(nullptr, app_options);
  srf_manipulation::register_codecs();  // moveit/* · arm/reset RPC 가 로봇으로 보낸다
  opencr_srf::register_buzzer_codecs();  // buzzer RPC
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  register_move_rpc(web.rpc(), app.context());
  register_arm_rpc(web.rpc(), app.context());
  register_llm_rpc(web.rpc(), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
