// multi-control ws 의 웹 Viz: 지도 · TF · 로봇 · odom · SLAM 패널 (지도 저장) · Navigation (목표 찍기 · 경로 · costmap) · 텔레옵 + 3D 지도 (map_surface).
//   map_surface 는 3D 탭에 색 점으로 그린다 (srf-map 의 Map 플러그인 — map_surface.js)
#include <cstdio>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "lds03_srf_web_plugin.hpp"
#include "nodes/avoid/avoid_node.hpp"
#include "nodes/dispatcher/dispatcher_node.hpp"
#include "nodes/group/group_node.hpp"
#include "nodes/rts/rts_node.hpp"
#include "nodes/traffic_scheduler/traffic_scheduler_node.hpp"
#include "srf_map/codecs.hpp"
#include "srf_nav/codecs.hpp"
#include "opencr_srf_web_plugin.hpp"
#include "opencr_srf/buzzer.hpp"
#include "realsense_srf_web_plugin.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_viz/web/web_rpc.hpp"
#include "srf_engine/qos.hpp"
#include "srf_localization_web_plugins.hpp"
#include "srf_map_web_plugins.hpp"
#include "srf_nav_web_plugins.hpp"
#include "srf_tf_web_plugins.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

// 미션 패널 (www/plugins/fleet.js): 배차 (DispatcherNode) 의 계획 · 시작 · 정지 · 진행 — 로봇마다 준비 (공유 지도) · 교통 (정점 · 기다림)
class FleetWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit FleetWebPlugin(multi_control::DispatcherNode* dispatcher) : VizWebPlugin({"fleet", "Fleet", "/plugins/fleet.js"}), dispatcher_(dispatcher) {}
  void configure(srf_viz::web::VizWebHost& host) override {
    auto* d = dispatcher_;
    const auto missing = [] {
      srf_engine::Json out = srf_engine::Json::object();
      out["error"] = "미션이 없다 (artifacts/viz/fleet/mission.json)";
      return out;
    };
    host.rpc().add("fleet/status", [d, missing](const srf_engine::Json&, const srf_viz::web::WebRpc::Notify&) { return d ? d->status() : missing(); });
    host.rpc().add("fleet/plan", [d, missing](const srf_engine::Json& p, const srf_viz::web::WebRpc::Notify&) {
      if (!d) return missing();
      try {
        return d->plan(p["policy"].as_string("reassign"), p["handoff"].as_double(3.0)).to_json();
      } catch (const std::exception& error) {
        srf_engine::Json out = srf_engine::Json::object();
        out["error"] = error.what();
        return out;
      }
    });
    host.rpc().add("fleet/run", [d, missing](const srf_engine::Json& p, const srf_viz::web::WebRpc::Notify&) {
      if (!d) return missing();
      srf_engine::Json out = srf_engine::Json::object();
      const std::string why = d->run(p["policy"].as_string("reassign"), p["handoff"].as_double(3.0));
      out["ok"] = why.empty();
      out["error"] = why;
      return out;
    });
    host.rpc().add("fleet/home", [d, missing](const srf_engine::Json&, const srf_viz::web::WebRpc::Notify&) {
      if (!d) return missing();
      srf_engine::Json out = srf_engine::Json::object();
      const std::string why = d->go_home();
      out["ok"] = why.empty();
      out["error"] = why;
      return out;
    });
    host.rpc().add("fleet/clear", [d, missing](const srf_engine::Json& p, const srf_viz::web::WebRpc::Notify&) {  // 치움: 끊긴 로봇의 자리를 푼다
      if (!d) return missing();
      const std::string why = d->clear_lost(p["robot"].as_string());
      srf_engine::Json out = srf_engine::Json::object();
      out["ok"] = why.empty();
      out["error"] = why;
      return out;
    });
    host.rpc().add("fleet/stop", [d, missing](const srf_engine::Json&, const srf_viz::web::WebRpc::Notify&) {
      if (!d) return missing();
      d->stop();
      srf_engine::Json out = srf_engine::Json::object();
      out["ok"] = true;
      return out;
    });
  }

 private:
  multi_control::DispatcherNode* dispatcher_;
};

// RTS 조작 (www/plugins/rts.js): 2D 지도에서 로봇 고르기 · 오른쪽 클릭 이동 · 경유지 · 정지 — 목표는 RtsNode 가 로봇마다 보낸다
//   rts/stop_all (Esc): RTS 목표 모두 + Fleet 미션 정지 (Fleet 패널의 정지와 같다)
class RtsWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  RtsWebPlugin(multi_control::RtsNode* rts, multi_control::DispatcherNode* dispatcher)
      : VizWebPlugin({"rts", "RTS", "/plugins/rts.js"}), rts_(rts), dispatcher_(dispatcher) {}
  void configure(srf_viz::web::VizWebHost& host) override {
    auto* rts = rts_;
    auto* d = dispatcher_;
    host.rpc().add("rts/go", [rts](const srf_engine::Json& p, const srf_viz::web::WebRpc::Notify&) {
      srf_engine::Json out = srf_engine::Json::object();
      if (p.contains("gather")) {  // 모으기: robots = [{app, x, y, yaw}] (지금 자리 · 경유지면 줄의 끝), gather = {x, y, yaw?}
        const auto& at = p["gather"];
        std::vector<multi_control::gather::Mover> movers;
        for (const auto& robot : p["robots"].as_array())
          movers.push_back({robot["app"].as_string(), robot["x"].as_double(), robot["y"].as_double(), robot["yaw"].as_double(0.0)});
        std::optional<double> yaw;
        if (at.contains("yaw") && !at["yaw"].is_null()) yaw = at["yaw"].as_double();
        std::map<std::string, multi_control::RtsNode::Pose> placed;
        srf_engine::Json refused = srf_engine::Json::object(), slots = srf_engine::Json::object();
        for (const auto& [tag, why] : rts->gather(movers, at["x"].as_double(), at["y"].as_double(), yaw, p["append"].as_bool(false), placed)) refused[tag] = why;
        for (const auto& [tag, pose] : placed) {
          srf_engine::Json slot = srf_engine::Json::object();
          slot["x"] = pose.x, slot["y"] = pose.y, slot["yaw"] = pose.yaw;
          slots[tag] = std::move(slot);
        }
        out["refused"] = std::move(refused);
        out["slots"] = std::move(slots);
        out["map"] = rts->has_map(movers);
        return out;
      }
      std::map<std::string, std::vector<multi_control::RtsNode::Pose>> goals;
      for (const auto& robot : p["robots"].as_array()) {
        auto& poses = goals[robot["app"].as_string()];
        for (const auto& pose : robot["poses"].as_array()) poses.push_back({pose["x"].as_double(), pose["y"].as_double(), pose["yaw"].as_double(0.0)});
      }
      srf_engine::Json refused = srf_engine::Json::object();
      for (const auto& [tag, why] : rts->go(goals, p["append"].as_bool(false))) refused[tag] = why;
      out["refused"] = std::move(refused);
      return out;
    });
    host.rpc().add("rts/stop", [rts](const srf_engine::Json& p, const srf_viz::web::WebRpc::Notify&) {
      std::vector<std::string> robots;
      for (const auto& app : p["apps"].as_array()) robots.push_back(app.as_string());
      rts->stop(robots);
      srf_engine::Json out = srf_engine::Json::object();
      out["ok"] = true;
      return out;
    });
    host.rpc().add("rts/stop_all", [rts, d](const srf_engine::Json&, const srf_viz::web::WebRpc::Notify&) {
      rts->stop_all();
      if (d) d->stop();
      srf_engine::Json out = srf_engine::Json::object();
      out["ok"] = true;
      out["fleet"] = d != nullptr;
      return out;
    });
    host.rpc().add("rts/status", [rts](const srf_engine::Json&, const srf_viz::web::WebRpc::Notify&) { return rts->status(); });
  }

 private:
  multi_control::RtsNode* rts_;
  multi_control::DispatcherNode* dispatcher_;
};

// 무리 (부대) 탭 (www/plugins/group.js): 번호 1..9 마다 로봇 이름 — GroupNode 가 가지고 토픽 "group" 으로 알린다.
//   고르기 · 정지는 RTS (rts.js) 가 한다 (window 이벤트 rts-select · rts-stop). RTS 의 Shift+숫자 · 숫자도 같은 무리를 쓴다
class GroupWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit GroupWebPlugin(multi_control::GroupNode* group) : VizWebPlugin({"group", "Group", "/plugins/group.js"}), group_(group) {}
  void configure(srf_viz::web::VizWebHost& host) override {
    auto* g = group_;
    host.rpc().add("group/status", [g](const srf_engine::Json&, const srf_viz::web::WebRpc::Notify&) { return g->status(); });
    host.rpc().add("group/save", [g](const srf_engine::Json& p, const srf_viz::web::WebRpc::Notify&) {
      std::vector<std::string> robots;
      for (const auto& name : p["robots"].as_array()) robots.push_back(name.as_string());
      const std::string why = g->save(static_cast<int>(p["id"].as_int(0)), std::move(robots));
      srf_engine::Json out = srf_engine::Json::object();
      out["ok"] = why.empty();
      out["error"] = why;
      return out;
    });
  }

 private:
  multi_control::GroupNode* group_;
};

int main(int argc, char** argv) {
  // --drone: 바퀴 로봇용 teleop 대신 드론용 teleop_drone (옆 · 위아래) 을 붙인다. 나머지 인자는 srf-viz 가 읽는다
  //   --artifacts DIR: App 파일의 뿌리 (기본 artifacts — 로봇 App 들과 나란히) — 이 App 의 폴더 = DIR/viz (공유 지도 · 그래프 · 미션 · 기록)
  bool drone = false;
  std::string artifacts = MULTI_CONTROL_VIZ_ARTIFACTS_DIR;
  std::vector<char*> rest{argv[0]};
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--drone") drone = true;
    else if (std::string(argv[i]) == "--artifacts" && i + 1 < argc) artifacts = argv[++i];
    else rest.push_back(argv[i]);
  }
  argc = static_cast<int>(rest.size());
  argv = rest.data();
  bool robot_given = false;  // 서버 모드: --robot 이 없으면 아무 로봇에도 먼저 붙지 않는다 (로봇이 이 PC 의 --peer-port 로 붙어 온다)
  for (int i = 1; i < argc; ++i) robot_given = robot_given || std::string(argv[i]) == "--robot";
  srf_viz::web::VizWebOptions options;
  options.overlay_root = MULTI_CONTROL_VIZ_WEB_ROOT;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) return 0;
  if (!robot_given) options.robot_host.clear();
  options.builtin_views.clear();  // 코어의 2D · 3D 는 로봇 한 대용 — 코어 Apps 플러그인이 "2D 맵" · "3D 맵" · 로봇별 뷰를 등록한다

  // 멀티 로봇: Apps 탭 (srf-viz) 에서 로봇 App 을 "대상" 으로 고르면 (2D/3D 의 App 표도) — 아래 지도 · TF · odom · SLAM · Navigation
  //   플러그인은 대상 로봇의 데이터만 받고, 보내는 명령 (지도 불러오기 · Initialpose · 목표) 도 그 로봇에게만 간다 (app.js setFocusRobot).
  //   Teleop 도 다른 패널처럼 고른 로봇에게만 (로봇 여럿인데 안 고르면 아무것도 안 보낸다). 장치 패널 (OpenCR · LDS-03 · RealSense · Camera) 은 패널 위 "App" 에서 고른 로봇 것.
  srf_engine::net::PeerNetworkOptions network;
  network.name = "viz";  // App 이름 = 파일 폴더 이름 (artifacts/viz)
  if (!options.robot_host.empty()) network.add_server(options.robot_host, options.robot_port);
  network.token = options.token;
  if (options.peer_port != 0) {  // 로봇이 붙어 오는 자리 (같은 토큰). 앱 이름은 로봇이 호스트명으로 밝힌다
    network.host = "0.0.0.0";
    network.port = options.peer_port;
    network.announce = false;
    network.relay = false;  // viz 는 가운데 허브지만 로봇끼리 토픽을 넘기지 않는다 (한 로봇의 cmd_vel 이 다른 로봇을 몰았다)
  }
  srf_engine::Context::Options app_options;
  app_options.name = network.name;
  app_options.network = std::move(network);
  app_options.artifacts_directory = artifacts;  // → <artifacts>/viz (없으면 만든다)
  opencr_srf::register_buzzer_codecs();
  srf_nav::register_codecs();  // 교통 관제가 로봇의 navigate_to_pose 를 부른다
  srf_map::register_codecs();  // 배차가 로봇의 map_catalog 를 부른다

  // 관제 (중앙 서버) 노드 — App 이 만들고 가진다 (이 App 의 fleet/ 에 그래프 · 미션이 있을 때): 교통 관제 → 배차 (배차가 교통 관제를 쓴다. App 은 반대 차례로 지운다)
  multi_control::DispatcherNode* dispatcher = nullptr;
  multi_control::RtsNode* rts = nullptr;
  multi_control::GroupNode* group = nullptr;
  srf_engine::App app(
      [&dispatcher, &rts, &group](srf_engine::Context& context) {
        std::vector<std::unique_ptr<srf_engine::Node>> nodes;
        // 로봇끼리 피하기: 로봇마다 다른 로봇 몸 자리를 보낸다 (미션이 없어도). 맨 먼저 만들어 맨 나중에 지운다 (다른 관제 노드가 로봇 자리를 묻는다)
        auto avoid = std::make_unique<multi_control::AvoidNode>(context);
        multi_control::AvoidNode* robots_at = avoid.get();
        nodes.push_back(std::move(avoid));
        multi_control::TrafficSchedulerNode* traffic_of_mission = nullptr;
        const std::string fleet_dir = context.artifacts_directory() + "/fleet";
        try {
          const auto mission = multi_control::fleet::Mission::load(fleet_dir + "/mission.json");
          auto traffic = std::make_unique<multi_control::TrafficSchedulerNode>(context, multi_control::fleet::Graph::load(fleet_dir + "/" + mission.graph));
          auto dispatch = std::make_unique<multi_control::DispatcherNode>(context, *traffic, mission, context.artifacts_directory(), robots_at);
          dispatcher = dispatch.get();
          traffic_of_mission = traffic.get();
          nodes.push_back(std::move(traffic));
          nodes.push_back(std::move(dispatch));
          std::printf("[viz-web] 관제: 지도 %s · 로봇 %zu 대 (%s)\n", mission.map.c_str(), mission.robots.size(), fleet_dir.c_str());
        } catch (const std::exception& error) {
          std::fprintf(stderr, "[viz-web] 관제 없음: %s\n", error.what());
        }
        // RTS 는 미션이 없어도 쓴다. 교통 관제보다 뒤에 만들어 먼저 지운다 (교통 관제를 부른다)
        auto rts_node = std::make_unique<multi_control::RtsNode>(context, traffic_of_mission, robots_at);
        rts = rts_node.get();
        nodes.push_back(std::move(rts_node));
        auto group_node = std::make_unique<multi_control::GroupNode>(context);  // 무리 (부대): 미션이 없어도 쓴다
        group = group_node.get();
        nodes.push_back(std::move(group_node));
        return nodes;
      },
      app_options);

  srf_viz::web::VizWebPluginRegistry registry;
  srf_viz::web::register_web_plugins(registry, {"apps"});  // 처음 탭: 모든 App · 로봇 대상 · 로봇 찾기 · 2D 맵 / 3D 맵 · 로봇별 뷰
  registry.add("fleet", [d = dispatcher] { return std::make_unique<FleetWebPlugin>(d); });  // 미션 패널 (배차 · 교통)
  srf_map::viz::register_web_plugins(registry, {"map", "markers"});
  srf_tf::viz::register_web_plugins(registry, {"tf"});
  srf_localization::viz::register_web_plugins(registry, {"odometry"});
  srf_nav::viz::register_web_plugins(registry, {"slam", "navigation"});
  registry.add("rts", [r = rts, d = dispatcher] { return std::make_unique<RtsWebPlugin>(r, d); });  // 2D 지도 RTS 조작 — navigation 뒤: 목표 찍기 모드가 켜져 있으면 그 도구가 왼쪽 클릭을 먼저 받는다
  registry.add("group", [g = group] { return std::make_unique<GroupWebPlugin>(g); });  // 무리 (부대) 탭 — RTS 탭 바로 뒤
  // teleop: 오른쪽 패널 (뷰를 보며 몬다) — 다른 패널처럼 맨 위 "App" 에서 고른 로봇에게 보낸다
  srf_viz::web::register_web_plugins(registry, {drone ? "teleop_drone" : "teleop", "diagnostics"});
  opencr_srf::viz::register_web_plugin(registry);
  lds03_srf::viz::register_web_plugin(registry);
  realsense_srf::viz::register_web_plugin(registry);
  options.forward_topics = {{"map_name", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED}};  // SLAM 패널이 보는 지금 지도 이름

  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  // OpenCR 패널의 Beep: 보는 로봇의 buzzer 서비스 (rpc "app" → 그 로봇에게만, web_rpc)
  web.rpc().add("buzzer", [&context = app.context()](const srf_engine::Json& params, const srf_viz::web::WebRpc::Notify&) {
    opencr_srf::BuzzerRequest request;
    request.frequency = static_cast<std::int32_t>(params["frequency"].as_int(2000));
    request.duration = static_cast<std::int32_t>(params["duration"].as_int(150));
    const auto response = context.services().call<opencr_srf::BuzzerRequest, opencr_srf::BuzzerResponse>("buzzer", request);
    srf_engine::Json result = srf_engine::Json::object();
    result["success"] = response.success;
    result["message"] = response.message;
    return result;
  });
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
