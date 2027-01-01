// RTS: 고른 로봇에게만 보내고, 실패는 도착이 아니고, 끊긴 로봇에게 안 닿은 정지는 다시 붙으면 닿는다
#include <atomic>
#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>

#include "nodes/fleet/fleet.hpp"
#include "nodes/rts/rts_node.hpp"
#include "nodes/traffic_scheduler/traffic_scheduler_node.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/node.hpp"
#include "srf_nav/codecs.hpp"
#include "test_framework.hpp"

using namespace multi_control;
using namespace std::chrono_literals;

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

// 멈추라고 할 때까지 가는 로봇. fails = 길이 막혔다고 답한다
struct Driver {
  srf_engine::Context context;
  srf_engine::Node node;
  std::atomic<bool> fails{false};
  std::atomic<int> goals{0}, stopped{0};
  srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> drive;
  Driver(const std::string& name, std::uint16_t port)
      : context(options(name, port)), node(context, "robot"), drive(node, srf_nav::NAVIGATE_TO_POSE_ACTION, [this](auto& handle) -> srf_nav::NavigateToPoseResult {
          ++goals;
          while (!fails && !handle.is_cancel_requested()) std::this_thread::sleep_for(5ms);
          if (handle.is_cancel_requested()) ++stopped, throw std::runtime_error("stopped");
          srf_nav::NavigateToPoseResult result;
          result.error_code = 1, result.error_msg = "blocked";
          return result;
        }) {}
};
}  // namespace

SRF_TEST(rts_sends_the_chosen_robots_and_a_stop_reaches_a_robot_that_comes_back) {
  srf_nav::register_codecs();
  Driver pak("pak", 9691), pa23("pa23", 9692);
  auto center = options("viz", 9693);
  for (const int port : {9691, 9692}) center.network.add_server("127.0.0.1", static_cast<std::uint16_t>(port));
  srf_engine::Context viz(center);
  RtsNode rts(viz, nullptr);
  const auto state = [&] { return rts.status()["pak"]["state"].as_string(); };
  CHECK(wait_for([&] { return rts.go({{"pak", {{1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}}}}, false).empty(); }));
  CHECK(wait_for([&] { return pak.goals > 0; }));

  pak.fails = true;
  CHECK(wait_for([&] { return state() == "failed"; }));  // 도착으로 읽지 않는다: 다음 곳으로 가지 않는다
  CHECK(rts.status()["pak"]["why"].as_string().find("blocked") != std::string::npos);
  CHECK_EQ(1, pak.goals.load());

  pak.fails = false;
  CHECK(rts.go({{"pak", {{1.0, 0.0, 0.0}}}}, false).empty());
  CHECK(wait_for([&] { return pak.goals > 1; }));
  CHECK_EQ(std::string(), rts.stop({"pak"}));
  CHECK(wait_for([&] { return pak.stopped > 0; }));
  CHECK_EQ(std::string("stopped"), state());

  CHECK(rts.go({{"pak", {{1.0, 0.0, 0.0}}}}, false).empty());
  CHECK(wait_for([&] { return pak.goals > 2; }));
  const int stopped = pak.stopped;
  viz.peer_network()->disconnect_server("127.0.0.1:9691");
  CHECK(wait_for([&] { return state() == "failed"; }));  // 끊겼다: 로봇은 모르고 계속 간다
  CHECK_EQ(std::string("pak"), rts.stop_all());           // 안 닿았다고 말한다
  CHECK_EQ(std::string("unstopped"), state());
  CHECK_EQ(stopped, pak.stopped.load());
  viz.peer_network()->connect_server("127.0.0.1:9691");
  CHECK(wait_for([&] { return state() == "stopped"; }));  // 다시 붙으면 닿는다
  CHECK(wait_for([&] { return pak.stopped > stopped; }));
  CHECK_EQ(0, pa23.goals.load());  // 고르지 않은 로봇에게는 아무것도 안 갔다

  srf_engine::Node panel(viz, "panel");  // 이 노드가 보내지 않은 목표도 세운다 (Navigation 패널, 끊기기 전의 미션)
  srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> nav(panel, srf_nav::NAVIGATE_TO_POSE_ACTION);
  const auto sent = nav.send_goal({}, {}, srf_engine::net::app_named("pa23"));
  CHECK(wait_for([&] { return pa23.goals > 0; }));
  CHECK_EQ(std::string(), rts.stop({"pa23"}));
  CHECK(wait_for([&] { return pa23.stopped > 0; }));
}

// 그래프 밖으로 나간 로봇은 정점을 내놓고, 빈 정점 가까이에 서면 그 정점에 선다
SRF_TEST(a_robot_off_the_graph_gives_up_its_vertex_and_settles_on_a_free_one) {
  srf_engine::Context viz(options("viz", 9694));
  const auto graph = fleet::Graph::load(std::string(MULTI_CONTROL_VIZ_ARTIFACTS) + "/fleet/graph.yaml");
  TrafficSchedulerNode traffic(viz, graph);
  const auto at = [&](const char* robot) { return traffic.status()[robot]["at"].as_string(); };
  const auto& nw = graph.vertices()[static_cast<std::size_t>(graph.find("nw"))];
  traffic.place("pak", "home1"), traffic.place("pa23", "nw");
  traffic.leave("pak");
  CHECK_EQ(std::string(), at("pak"));
  CHECK(!traffic.assign("pak", "goal1", "order", nullptr));  // 어디 있는지 모른다
  traffic.settle("pak", nw.x, nw.y, 0.25);                     // pa23 이 서 있다
  CHECK_EQ(std::string(), at("pak"));
  traffic.leave("pa23");
  traffic.settle("pak", nw.x + 0.3, nw.y, 0.25);
  CHECK_EQ(std::string(), at("pak"));
  traffic.settle("pak", nw.x + 0.1, nw.y, 0.25);
  CHECK_EQ(std::string("nw"), at("pak"));
}
