// 배차 · 교통 관제: 로봇의 E-STOP 이 미션을 끝낸다. 풀어도 저절로 다시 가지 않는다
#include <atomic>
#include <chrono>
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
  std::atomic<bool> on{false}, arrives{false};
  std::atomic<int> goals{0};
  srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> drive;
  Robot(const std::string& name, std::uint16_t port)
      : context(options(name, port)), node(context, "robot"), drive(node, srf_nav::NAVIGATE_TO_POSE_ACTION, [this](auto& handle) -> srf_nav::NavigateToPoseResult {
          ++goals;
          while (!on && !arrives && !handle.is_cancel_requested()) std::this_thread::sleep_for(5ms);
          if (on || handle.is_cancel_requested()) throw std::runtime_error("stopped");  // 돌려주면 도착이 된다
          return {};
        }) {
    node.create_service<srf_map::PutMapFileRequest, srf_map::PutMapFileResponse>("map_catalog/put_map_file", [](const srf_map::PutMapFileRequest&) { return srf_map::PutMapFileResponse{true, ""}; });
    node.create_service<srf_map::LoadMapRequest, srf_map::LoadMapResponse>("map_catalog/load_map", [](const srf_map::LoadMapRequest&) { return srf_map::LoadMapResponse{srf_map::LoadMapResponse::RESULT_SUCCESS}; });
    node.create_timer(0.1, [this] { node.publish("hardware/e_stop", msgs::Bool{on}, srf_engine::QOS_LATCHED); });
  }
};
}  // namespace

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
