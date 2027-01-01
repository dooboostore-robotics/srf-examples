// 배차 · 교통 관제: 로봇의 E-STOP 이 미션을 끝낸다. 풀어도 저절로 다시 가지 않는다
#include <atomic>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include "core/fleet_client.hpp"
#include "nodes/dispatcher/dispatcher_node.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_map/codecs.hpp"
#include "srf_map/map_srv.hpp"
#include "srf_nav/msgs.hpp"
#include "test_framework.hpp"

using namespace multi_control;
using namespace std::chrono_literals;
namespace msgs = srf_engine::msgs;

namespace {
srf_engine::Context::Options options(const std::string& name, std::uint16_t port) {
  srf_engine::Context::Options o;
  o.name = o.network.name = name, o.network.host = "127.0.0.1", o.network.port = port, o.network.announce = false, o.network.security = false;
  return o;
}

template <class Done>
bool wait_for(Done done) {
  for (int i = 0; i < 1000; ++i) {
    if (done()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

// 지도를 받고, 주행 목표를 끝없이 가고, 누르면 하던 주행이 끝나는 로봇 (opencr-srf EStopNode 가 하는 만큼)
struct Robot {
  srf_engine::Context context;
  srf_engine::Node node;
  std::atomic<bool> on{false}, arrives{false}, dropped{false};
  std::atomic<int> goals{0}, cleared{0}, reset{0}, loaded{0};
  srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> drive;
  Robot(const std::string& name, std::uint16_t port)
      : context(options(name, port)), node(context, "robot"), drive(node, srf_nav::NAVIGATE_TO_POSE_ACTION, [this](auto& handle) -> srf_nav::NavigateToPoseResult {
          ++goals;
          while (!on && !arrives && !handle.is_cancel_requested()) std::this_thread::sleep_for(5ms);
          if (handle.is_cancel_requested()) dropped = true;
          if (on || handle.is_cancel_requested()) throw std::runtime_error("stopped");  // 돌려주면 도착이 된다
          return {};
        }) {
    node.create_service<srf_map::PutMapFileRequest, srf_map::PutMapFileResponse>("map_catalog/put_map_file", [](const srf_map::PutMapFileRequest&) { return srf_map::PutMapFileResponse{true, ""}; });
    node.create_service<srf_map::LoadMapRequest, srf_map::LoadMapResponse>("map_catalog/load_map", [this](const srf_map::LoadMapRequest&) { return ++loaded, srf_map::LoadMapResponse{srf_map::LoadMapResponse::RESULT_SUCCESS}; });
    node.create_service<msgs::TriggerRequest, msgs::TriggerResponse>("global_costmap/clear_entirely_global_costmap", [this](const msgs::TriggerRequest&) { return ++cleared, msgs::TriggerResponse{true, ""}; });
    node.create_service<msgs::TriggerRequest, msgs::TriggerResponse>("point_cloud_reconstruction/reset", [this](const msgs::TriggerRequest&) { return ++reset, msgs::TriggerResponse{true, ""}; });
    node.create_timer(0.1, [this] { node.publish("hardware/e_stop", msgs::Bool{on}, srf_engine::QOS_LATCHED); });
  }
};
}  // namespace

SRF_TEST(a_drive_that_ends_with_an_error_code_is_not_an_arrival) {
  srf_nav::register_codecs();
  srf_engine::Context robot(options("pak", 9679));
  srf_engine::Node node(robot, "robot");
  std::atomic<int> goals{0};
  srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> drive(node, srf_nav::NAVIGATE_TO_POSE_ACTION, [&](auto&) {
    ++goals;
    srf_nav::NavigateToPoseResult result;  // bt_navigator 는 못 가도 결과를 돌려준다
    result.error_code = srf_nav::NavigateToPoseResult::UNKNOWN, result.error_msg = "no way";
    return result;
  });
  auto center = options("viz", 9680);
  center.network.add_server("127.0.0.1", 9679);
  srf_engine::Context viz(center);
  const std::string fleet_folder = std::string(MULTI_CONTROL_VIZ_ARTIFACTS) + "/fleet/";
  const auto mission = fleet::Mission::load(fleet_folder + "mission.json");
  TrafficSchedulerNode traffic(viz, fleet::Graph::load(fleet_folder + mission.graph));
  traffic.place("pak", mission.robots[0].home);
  std::atomic<bool> arrived{false};
  CHECK(traffic.assign("pak", mission.robots[0].goal, "order", [&] { arrived = true; }));
  CHECK(wait_for([&] { return goals > 1; }));  // 같은 구간을 다시 보낸다
  CHECK_EQ(mission.robots[0].home, traffic.status()["pak"]["at"].as_string());  // 떠난 적이 없다
  CHECK(!arrived);
}

SRF_TEST(e_stop_of_one_robot_ends_the_mission_and_the_reset_starts_nothing) {
  srf_nav::register_codecs(), srf_map::register_codecs();
  Robot pak("pak", 9671), pa23("pa23", 9672);
  auto center = options("viz", 9673);
  for (const int port : {9671, 9672}) center.network.add_server("127.0.0.1", static_cast<std::uint16_t>(port));
  srf_engine::Context viz(center);
  const std::string artifacts = MULTI_CONTROL_VIZ_ARTIFACTS;
  auto mission = fleet::Mission::load(artifacts + "/fleet/mission.json");
  for (auto& robot : mission.robots) robot.backlog = 0.0;  // 모두 바로 보낸다
  TrafficSchedulerNode traffic(viz, fleet::Graph::load(artifacts + "/fleet/" + mission.graph));
  DispatcherNode dispatcher(viz, traffic, mission, artifacts);
  const auto started = [&] { return dispatcher.run("keep", 0.0).empty(); };
  const auto press_and_reset = [&] {
    pak.on = true;
    std::this_thread::sleep_for(700ms);
    pak.on = false;
  };
  CHECK(wait_for([&] { return dispatcher.present_mission().robots.size() == 2 && started(); }));
  CHECK(wait_for([&] { return pak.goals > 0 && pa23.goals > 0; }));
  CHECK(wait_for([&] { return pak.cleared > 2 && pa23.cleared > 2 && pak.reset > 2 && pa23.reset > 2; }));  // 지도를 받은 로봇은 자리를 잡기 전에 찍힌 장애물을 지운다

  press_and_reset();
  int before = pak.goals;
  const int others = pa23.goals;
  std::this_thread::sleep_for(3s);
  CHECK_EQ(before, pak.goals.load());
  CHECK_EQ(others, pa23.goals.load());  // 미션 전체가 끝난다: 다른 로봇도 선다
  CHECK(dispatcher.status()["run"]["finished"].as_bool());

  CHECK(started());  // 사람이 다시 시작하면 간다
  CHECK(wait_for([&] { return pak.goals > before; }));
  pak.arrives = true;
  CHECK(wait_for([&] { return pak.goals > before + 1; }));  // 출발점을 떠났다
  dispatcher.stop();
  std::this_thread::sleep_for(500ms);
  pak.arrives = false, before = pak.goals;
  CHECK(dispatcher.go_home().empty());
  CHECK(wait_for([&] { return pak.goals > before; }));
  press_and_reset();  // 출발점으로 가던 중
  before = pak.goals;
  std::this_thread::sleep_for(3s);
  CHECK_EQ(before, pak.goals.load());
}

// Qt 뷰어처럼 다른 App 에서 부탁한다: 관제는 하나뿐이고, 고른 로봇 (★) 과 상관없이 그것을 찾는다
SRF_TEST(a_viewer_of_another_app_asks_the_one_dispatcher) {
  srf_nav::register_codecs(), srf_map::register_codecs();
  Robot pak("pak", 9674);
  srf_engine::Context qt(options("viz_qt", 9675));
  const FleetClient fleet(qt);
  std::string why;
  try {
    (void)fleet.status();
  } catch (const srf_engine::ServiceNotFoundError& error) {
    why = error.what();
  }
  CHECK(why.find("viz-web") != std::string::npos);  // 어디에 붙어야 하는지 말한다

  auto center = options("viz", 9676);
  for (const int port : {9674, 9675}) center.network.add_server("127.0.0.1", static_cast<std::uint16_t>(port));
  srf_engine::Context viz(center);
  const std::string artifacts = MULTI_CONTROL_VIZ_ARTIFACTS;
  auto mission = fleet::Mission::load(artifacts + "/fleet/mission.json");
  for (auto& robot : mission.robots) robot.backlog = 0.0;
  TrafficSchedulerNode traffic(viz, fleet::Graph::load(artifacts + "/fleet/" + mission.graph));
  DispatcherNode dispatcher(viz, traffic, mission, artifacts);

  const srf_engine::net::detail::PublishTargetScope star(srf_engine::net::app_named("pak"));  // ★ = 로봇
  CHECK(wait_for([&] {
    try {
      const srf_engine::Json status = fleet.status();
      return status["robots"].as_array().at(0)["state"].as_string() == "ready";
    } catch (const std::exception&) {
      return false;  // 아직 안 붙었다
    }
  }));
  CHECK_EQ(std::size_t{1}, fleet.plan("keep", 0.0)["jobs"].as_array().size());  // 붙은 로봇의 것만
  CHECK(!fleet.run("no such policy", 0.0).success);
  CHECK(!fleet.run("keep", -1.0).success);
  bool refused = false;
  try {
    refused = !qt.services().call<msgs::String, msgs::TriggerResponse>("dispatcher/run", {"{broken"}, srf_engine::net::app_named("viz")).success;
  } catch (const std::exception&) {
    refused = true;
  }
  CHECK(refused);  // 못 읽은 요청으로 떠나지 않는다
  CHECK(fleet.run("keep", 0.0).success);
  CHECK(wait_for([&] { return pak.goals > 0; }));
  CHECK(!fleet.run("keep", 0.0).success);  // 이미 돌고 있다
  CHECK(!fleet.go_home().success);
  CHECK(fleet.stop().success);
  CHECK(dispatcher.status()["run"]["finished"].as_bool());
  const int before = pak.goals;
  std::this_thread::sleep_for(2s);
  CHECK_EQ(before, pak.goals.load());
}

// 홈으로가 로봇을 차례로 보내는 사이에 멈추기가 끼어도, 나머지가 멈춘 뒤에 떠나지 않는다
SRF_TEST(a_stop_during_go_home_leaves_no_robot_on_its_way) {
  srf_nav::register_codecs(), srf_map::register_codecs();
  Robot pak("pak", 9677), pa23("pa23", 9678);
  auto center = options("viz", 9679);
  for (const int port : {9677, 9678}) center.network.add_server("127.0.0.1", static_cast<std::uint16_t>(port));
  srf_engine::Context viz(center);
  const std::string artifacts = MULTI_CONTROL_VIZ_ARTIFACTS;
  auto mission = fleet::Mission::load(artifacts + "/fleet/mission.json");
  for (auto& robot : mission.robots) robot.backlog = 0.0;
  TrafficSchedulerNode traffic(viz, fleet::Graph::load(artifacts + "/fleet/" + mission.graph));
  DispatcherNode dispatcher(viz, traffic, mission, artifacts);
  const auto both = [&](const char* what) {  // 두 로봇 모두 비었나 · 모두 찼나 · 섞였나
    const srf_engine::Json status = traffic.status();
    const bool one = status["pak"][what].as_string().empty(), other = status["pa23"][what].as_string().empty();
    return one != other ? std::string("mixed") : std::string(one ? "empty" : "set");
  };
  CHECK(wait_for([&] { return dispatcher.present_mission().robots.size() == 2 && dispatcher.run("keep", 0.0).empty(); }));
  CHECK(wait_for([&] { return pak.goals > 0 && pa23.goals > 0; }));
  pak.arrives = pa23.arrives = true;
  CHECK(wait_for([&] { return pak.goals > 1 && pa23.goals > 1; }));  // 둘 다 출발점을 떠났다
  dispatcher.stop();
  pak.arrives = pa23.arrives = false;
  int sent = 0;
  for (int i = 0; i < 600; ++i) {
    CHECK(wait_for([&] { return both("heading") == "empty"; }));
    std::string why;
    std::atomic<bool> going{false};
    std::thread home([&] { going = true, why = dispatcher.go_home(); });
    while (!going) {
    }
    for (const auto until = std::chrono::steady_clock::now() + i * 100ns; std::chrono::steady_clock::now() < until;) {  // 0 ~ 60 µs: 두 로봇을 보내는 사이를 훑는다
    }
    dispatcher.stop();
    home.join();
    if (why.empty()) ++sent, CHECK(both("order") != "mixed");
    dispatcher.stop();
  }
  CHECK(sent > 100);
}

// 끊긴 로봇은 아직 거기 있다: 그 자리와 가던 정점으로 다른 로봇을 보내지 않는다. 연결만 끊겼던 로봇은 있던 자리에서 이어 간다
SRF_TEST(the_place_of_a_robot_that_disconnected_stays_closed) {
  srf_nav::register_codecs(), srf_map::register_codecs();
  auto pak = std::make_unique<Robot>("pak", 9667);
  Robot pa23("pa23", 9668);
  auto center = options("viz", 9669);
  for (const int port : {9667, 9668}) center.network.add_server("127.0.0.1", static_cast<std::uint16_t>(port));
  srf_engine::Context viz(center);
  const std::string artifacts = MULTI_CONTROL_VIZ_ARTIFACTS;
  auto mission = fleet::Mission::load(artifacts + "/fleet/mission.json");
  for (auto& robot : mission.robots) {
    robot.backlog = robot.name == "pak" ? 0.0 : 1000.0;  // pa23 의 주문은 보내지 않는다
    if (robot.name == "pa23") robot.home = "goal2";     // pak 이 가던 nw 의 옆
  }
  TrafficSchedulerNode traffic(viz, fleet::Graph::load(artifacts + "/fleet/" + mission.graph));
  DispatcherNode dispatcher(viz, traffic, mission, artifacts);
  const auto state = [&] { return dispatcher.status()["robots"].as_array().at(0)["state"].as_string(); };
  const auto at = [&](const char* what) { return traffic.status()["pak"][what].as_string(); };
  CHECK(wait_for([&] { return dispatcher.present_mission().robots.size() == 2 && dispatcher.run("keep", 0.0).empty(); }));
  CHECK(wait_for([&] { return pak->goals > 0; }));  // home1 을 떠나 nw 로 간다

  auto* network = viz.peer_network();
  network->remove_server("127.0.0.1:9667");  // 연결만 끊긴다: 로봇은 nw 로 계속 간다
  CHECK(wait_for([&] { return state() == "waiting"; }));
  CHECK_EQ(std::string("home1"), at("at"));
  CHECK_EQ(std::string("nw"), at("heading"));
  CHECK(traffic.assign("pa23", "nw", "order", nullptr));
  std::this_thread::sleep_for(2s);
  CHECK_EQ(0, pa23.goals.load());  // 기다린다

  const int goals = pak->goals, loaded = pak->loaded;
  network->add_server(srf_engine::net::PeerServer("127.0.0.1:9667"));
  CHECK(wait_for([&] { return state() == "ready"; }));
  std::this_thread::sleep_for(2s);
  CHECK_EQ(loaded, pak->loaded.load());  // 지도를 다시 넣으면 로봇은 출발점에 있는 줄 안다
  CHECK_EQ(goals, pak->goals.load());    // 저절로 가지 않는다
  CHECK_EQ(0, pa23.goals.load());
  CHECK(!dispatcher.run("keep", 0.0).empty());  // 출발점에 없다

  (void)dispatcher.stop();
  pak->arrives = true;
  CHECK(wait_for([&] { return dispatcher.go_home().empty(); }));
  CHECK(wait_for([&] { return at("at") == "home1" && at("heading").empty(); }));
  CHECK_EQ(goals + 2, pak->goals.load());  // 가던 nw 에 닿은 다음에 돌아온다

  CHECK(traffic.assign("pa23", "nw", "order", nullptr));
  CHECK(wait_for([&] { return pa23.goals > 0; }));  // 풀렸다

  pak.reset();
  CHECK(wait_for([&] { return state() == "waiting"; }));
  CHECK_EQ(std::string("home1"), at("at"));
  pak = std::make_unique<Robot>("pak", 9667);  // 새로 켠 App: 처음처럼
  CHECK(wait_for([&] { return state() == "ready"; }));
  CHECK_EQ(1, pak->loaded.load());
}

// 사람이 치운 로봇: 자리가 풀린다. 같은 App 이 다시 붙어도 지도부터 받고, 하던 주행은 거둔다
SRF_TEST(a_robot_that_was_taken_away_frees_its_place_and_drops_its_old_goal) {
  srf_nav::register_codecs(), srf_map::register_codecs();
  Robot pak("pak", 9664), pa23("pa23", 9665);
  auto center = options("viz", 9666);
  for (const int port : {9664, 9665}) center.network.add_server("127.0.0.1", static_cast<std::uint16_t>(port));
  srf_engine::Context viz(center);
  const std::string artifacts = MULTI_CONTROL_VIZ_ARTIFACTS;
  auto mission = fleet::Mission::load(artifacts + "/fleet/mission.json");
  for (auto& robot : mission.robots) {
    robot.backlog = robot.name == "pak" ? 0.0 : 1000.0;
    if (robot.name == "pa23") robot.home = "goal2";  // pak 이 가던 nw 의 옆
  }
  TrafficSchedulerNode traffic(viz, fleet::Graph::load(artifacts + "/fleet/" + mission.graph));
  DispatcherNode dispatcher(viz, traffic, mission, artifacts);
  const auto state = [&] { return dispatcher.status()["robots"].as_array().at(0)["state"].as_string(); };
  CHECK(wait_for([&] { return dispatcher.present_mission().robots.size() == 2 && dispatcher.run("keep", 0.0).empty(); }));
  CHECK(wait_for([&] { return pak.goals > 0; }));
  CHECK(!dispatcher.clear("pak").empty());      // 붙어 있다
  CHECK(!dispatcher.clear("nobody").empty());

  auto* network = viz.peer_network();
  network->remove_server("127.0.0.1:9664");  // 로봇은 nw 로 계속 간다
  CHECK(wait_for([&] { return state() == "waiting" && traffic.status()["pak"]["heading"].as_string() == "nw"; }));
  CHECK(traffic.assign("pa23", "nw", "order", nullptr));
  CHECK_EQ(std::string(), dispatcher.clear("pak"));
  CHECK(wait_for([&] { return pa23.goals > 0; }));  // 풀렸다

  const int goals = pak.goals;
  CHECK(!pak.dropped);
  network->add_server(srf_engine::net::PeerServer("127.0.0.1:9664"));
  CHECK(wait_for([&] { return state() == "ready"; }));
  CHECK_EQ(2, pak.loaded.load());
  CHECK(wait_for([&] { return pak.dropped.load(); }));  // 옛 목표로 떠나지 않는다
  CHECK_EQ(std::string("home1"), traffic.status()["pak"]["at"].as_string());
  CHECK_EQ(goals, pak.goals.load());
}

// 미션 중에 로봇이 끊겨도 미션은 이어진다: 그 주문은 제 주문을 끝낸 다른 로봇이 한다. 다시 붙은 로봇은 저절로 떠나지 않는다
SRF_TEST(the_order_of_a_robot_that_disconnected_goes_to_another_robot) {
  srf_nav::register_codecs(), srf_map::register_codecs();
  Robot pak("pak", 9661), pa23("pa23", 9662);
  pa23.arrives = true;
  auto center = options("viz", 9663);
  for (const int port : {9661, 9662}) center.network.add_server("127.0.0.1", static_cast<std::uint16_t>(port));
  srf_engine::Context viz(center);
  const std::string artifacts = MULTI_CONTROL_VIZ_ARTIFACTS;
  auto mission = fleet::Mission::load(artifacts + "/fleet/mission.json");
  for (auto& robot : mission.robots) {
    robot.backlog = 0.0;
    if (robot.name == "pak") robot.goal = "goal2";  // nw 를 지나야 갈 수 있다
  }
  TrafficSchedulerNode traffic(viz, fleet::Graph::load(artifacts + "/fleet/" + mission.graph));
  DispatcherNode dispatcher(viz, traffic, mission, artifacts);
  const auto run = [&] { return dispatcher.status()["run"]; };
  const auto state = [&] { return dispatcher.status()["robots"].as_array().at(0)["state"].as_string(); };
  CHECK(wait_for([&] { return dispatcher.present_mission().robots.size() == 2 && dispatcher.run("keep", 0.0).empty(); }));
  CHECK(wait_for([&] { return pak.goals > 0; }));  // nw 로 간다

  auto* network = viz.peer_network();
  network->remove_server("127.0.0.1:9661");
  CHECK(wait_for([&] { return state() == "waiting" && traffic.status()["pa23"]["at"].as_string() == "goal3" && !run()["waiting"]["J17"].as_string().empty(); }));
  const int goals = pak.goals, others = pa23.goals;
  network->add_server(srf_engine::net::PeerServer("127.0.0.1:9661"));
  CHECK(wait_for([&] { return state() == "ready"; }));
  std::this_thread::sleep_for(2s);
  CHECK_EQ(goals, pak.goals.load());
  CHECK_EQ(others, pa23.goals.load());  // pak 이 nw 에 있다: 길로 들어가 기다리지 않는다
  CHECK(!run()["finished"].as_bool());

  network->remove_server("127.0.0.1:9661");
  CHECK(wait_for([&] { return state() == "waiting"; }));
  CHECK_EQ(std::string(), dispatcher.clear("pak"));
  CHECK(wait_for([&] { return run()["finished"].as_bool(); }));
  CHECK_EQ(std::string("goal2"), traffic.status()["pa23"]["at"].as_string());
  CHECK_EQ(std::string("pak"), run()["handed"]["J17"].as_string());
  CHECK_EQ(std::size_t{2}, run()["arrived"].as_object().size());
}

// 끊긴 로봇에게는 정지가 닿지 않는다: 멈췄다고 하지 않고, 다시 붙은 뒤의 정지는 닿는다
SRF_TEST(a_stop_does_not_claim_a_disconnected_robot) {
  srf_nav::register_codecs();
  Robot pak("pak", 9659);
  auto center = options("viz", 9660);
  center.network.add_server("127.0.0.1", 9659);
  srf_engine::Context viz(center);
  const std::string fleet_folder = std::string(MULTI_CONTROL_VIZ_ARTIFACTS) + "/fleet/";
  const auto mission = fleet::Mission::load(fleet_folder + "mission.json");
  TrafficSchedulerNode traffic(viz, fleet::Graph::load(fleet_folder + mission.graph));
  traffic.place("pak", "home1");
  CHECK(traffic.assign("pak", "goal1", "order", nullptr));
  CHECK(wait_for([&] { return pak.goals > 0; }));
  auto* network = viz.peer_network();
  network->remove_server("127.0.0.1:9659");
  CHECK(wait_for([&] { return network->peers().empty(); }));
  CHECK_EQ(std::string("pak"), traffic.cancel_all());
  traffic.disconnected("pak");
  CHECK_EQ(std::string("pak"), traffic.cancel_all());
  CHECK(!pak.dropped);
  network->add_server(srf_engine::net::PeerServer("127.0.0.1:9659"));
  CHECK(wait_for([&] { return traffic.cancel_all().empty(); }));
  CHECK(wait_for([&] { return pak.dropped.load(); }));
}

// 주문을 끝낸 로봇도 끊겼다가 다시 붙으면 이 미션의 주문을 더 받지 않는다: 저절로 떠나지 않는다
SRF_TEST(a_robot_that_came_back_takes_no_order_of_the_mission) {
  srf_nav::register_codecs(), srf_map::register_codecs();
  Robot pak("pak", 9656), pa23("pa23", 9657);
  pa23.arrives = true;
  auto center = options("viz", 9658);
  for (const int port : {9656, 9657}) center.network.add_server("127.0.0.1", static_cast<std::uint16_t>(port));
  srf_engine::Context viz(center);
  const std::string artifacts = MULTI_CONTROL_VIZ_ARTIFACTS;
  auto mission = fleet::Mission::load(artifacts + "/fleet/mission.json");
  for (auto& robot : mission.robots) robot.backlog = 0.0;
  TrafficSchedulerNode traffic(viz, fleet::Graph::load(artifacts + "/fleet/" + mission.graph));
  DispatcherNode dispatcher(viz, traffic, mission, artifacts);
  const auto state = [&](std::size_t robot) { return dispatcher.status()["robots"].as_array().at(robot)["state"].as_string(); };
  CHECK(wait_for([&] { return dispatcher.present_mission().robots.size() == 2 && dispatcher.run("keep", 0.0).empty(); }));
  CHECK(wait_for([&] { return pak.goals > 0 && traffic.status()["pa23"]["at"].as_string() == "goal3"; }));
  auto* network = viz.peer_network();
  network->remove_server("127.0.0.1:9657");
  CHECK(wait_for([&] { return state(1) == "waiting"; }));
  network->add_server(srf_engine::net::PeerServer("127.0.0.1:9657"));
  CHECK(wait_for([&] { return state(1) == "ready"; }));
  const int goals = pa23.goals;
  network->remove_server("127.0.0.1:9656");
  CHECK(wait_for([&] { return state(0) == "waiting"; }));
  CHECK_EQ(std::string(), dispatcher.clear("pak"));  // 길은 비었다
  std::this_thread::sleep_for(2s);
  CHECK_EQ(goals, pa23.goals.load());
  CHECK(!dispatcher.status()["run"]["waiting"]["J17"].as_string().empty());
  CHECK(dispatcher.status()["run"]["handed"].as_object().empty());
}

// 미션을 시작하기 전에 끊긴 로봇의 자리도 막혀 있다: 그리로 지나야 하면 주문을 넘기지 않고, 치웠다고 하면 넘긴다
SRF_TEST(a_place_closed_before_the_mission_also_holds_the_order) {
  srf_nav::register_codecs(), srf_map::register_codecs();
  Robot pak("pak", 9641), pa23("pa23", 9642), sikpi("sikpi", 9643);
  pa23.arrives = true;
  auto center = options("viz", 9644);
  for (const int port : {9641, 9642, 9643}) center.network.add_server("127.0.0.1", static_cast<std::uint16_t>(port));
  srf_engine::Context viz(center);
  const std::string artifacts = MULTI_CONTROL_VIZ_ARTIFACTS;
  auto mission = fleet::Mission::load(artifacts + "/fleet/mission.json");
  for (auto& robot : mission.robots) {
    robot.backlog = 0.0;
    if (robot.name == "pak") robot.goal = "goal2";  // nw 를 지나야 한다
    if (robot.name == "sikpi") robot.home = "nw";
  }
  TrafficSchedulerNode traffic(viz, fleet::Graph::load(artifacts + "/fleet/" + mission.graph));
  DispatcherNode dispatcher(viz, traffic, mission, artifacts);
  const auto state = [&](std::size_t robot) { return dispatcher.status()["robots"].as_array().at(robot)["state"].as_string(); };
  CHECK(wait_for([&] { return dispatcher.present_mission().robots.size() == 3 && state(0) == "ready" && state(1) == "ready" && state(2) == "ready"; }));
  auto* network = viz.peer_network();
  network->remove_server("127.0.0.1:9643");
  CHECK(wait_for([&] { return state(2) == "waiting"; }));
  CHECK_EQ(std::string(), dispatcher.run("keep", 0.0));
  CHECK(wait_for([&] { return traffic.status()["pa23"]["at"].as_string() == "goal3"; }));
  const int others = pa23.goals;
  network->remove_server("127.0.0.1:9641");
  CHECK(wait_for([&] { return !dispatcher.status()["run"]["waiting"]["J17"].as_string().empty(); }));
  CHECK_EQ(others, pa23.goals.load());
  CHECK_EQ(std::string(), dispatcher.clear("sikpi"));
  CHECK(wait_for([&] { return dispatcher.status()["run"]["finished"].as_bool(); }));
}
