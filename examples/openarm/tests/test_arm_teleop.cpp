// 화면의 팔 명령 (openarm-srf/viz/core/arm_teleop.hpp): 팔의 답을 기다리는 동안 관절 값이 와도 답을 읽는다. ./run-tests.sh
#include <atomic>
#include <chrono>
#include <future>
#include <stdexcept>
#include <string>
#include <thread>

#include "core/arm_teleop.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_viz/web/web_rpc.hpp"
#include "test_framework.hpp"
#include "tests/fake_arm.hpp"
#include "web/arm_teleop_rpc.hpp"

namespace {

using srf_engine::Json;
using namespace std::chrono_literals;
namespace control = srf_engine::msgs::control;

srf_engine::Context::Options app(const std::string& name, std::size_t threads) {
  srf_engine::Context::Options options;
  options.name = name;
  options.executor_threads = threads;
  options.network.security = false;
  options.network.host = "127.0.0.1";
  options.network.port = 0;
  options.network.announce = false;
  options.network.trust_known_apps = true;
  return options;
}

Json call(srf_viz::web::WebRpc& rpc, const std::string& method, const std::string& params, const std::string& to = "") {
  auto answer = std::make_shared<std::promise<std::string>>();
  auto text = answer->get_future();
  rpc.handle(R"({"id":1,"method":")" + method + R"(","app":")" + to + R"(","params":)" + params + "}", [answer](std::string reply) { answer->set_value(std::move(reply)); });
  if (text.wait_for(20s) != std::future_status::ready) throw std::runtime_error("no answer to " + method);
  return Json::parse(text.get()).value();
}

}  // namespace

SRF_TEST(arm_teleop_refuses_an_app_without_threads) {
  srf_engine::Context viz(app("viz_web", 0));
  bool refused = false;
  try {
    openarm_srf::viz::ArmTeleop teleop(viz, openarm_srf::ArmsConfig(), nullptr);
  } catch (const std::invalid_argument&) {
    refused = true;
  }
  CHECK(refused);
}

SRF_TEST(arm_teleop_reads_the_answer_of_the_arm_while_joint_states_come) {
  srf_engine::Context arm(app("arm", 0));
  srf_engine::ActionServer<control::FollowJointTrajectoryGoal, control::FollowJointTrajectoryFeedback, control::FollowJointTrajectoryResult> controller(
      arm, "left/follow_joint_trajectory", [](auto&) { return control::FollowJointTrajectoryResult{}; },
      [&arm](const control::FollowJointTrajectoryGoal&) {  // 관절 값이 답보다 먼저 간다
        srf_engine::msgs::JointState state;
        state.name = {"joint"}, state.position = {0.0};
        arm.topics().publish("joint_states", state);
        std::this_thread::sleep_for(200ms);
        return true;
      });

  auto options = app("viz_web", 2);
  options.network.add_server("127.0.0.1", arm.peer_network()->port());
  srf_engine::Context viz(options);
  openarm_srf::viz::ArmTeleop teleop(viz, openarm_srf::ArmsConfig(Json::parse(R"({"controllers": {"left": ["joint"]}})").value()), nullptr);
  for (int i = 0; i < 500 && viz.services().owners("left/follow_joint_trajectory/send_goal").empty(); ++i) std::this_thread::sleep_for(10ms);
  std::this_thread::sleep_for(500ms);  // 팔이 이 App 의 구독을 알 때까지

  const auto token = teleop.start().token;
  const auto asked = std::chrono::steady_clock::now();
  const auto answer = teleop.move(token, "left", {0.1}, 0.5);
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - asked).count();
  std::printf("  answered in %.2f s: %s\n", seconds, answer.error.c_str());
  CHECK(!answer.taken && answer.error.empty());
  CHECK(seconds < 1.0);
}

// 화면의 rpc 는 고른 App (★) 에게 간다. 다른 App (아이폰) 을 고른 채 눌러도 팔은 서야 한다
SRF_TEST(arm_teleop_stops_the_arm_while_the_page_shows_another_app) {
  srf_engine::Context arm(app("arm", 2)), phones(app("phones", 0));
  std::atomic<bool> stopped{false};
  srf_engine::ActionServer<control::FollowJointTrajectoryGoal, control::FollowJointTrajectoryFeedback, control::FollowJointTrajectoryResult> controller(
      arm, "left/follow_joint_trajectory", [&stopped](auto& goal) {
        for (int i = 0; i < 1000 && !goal.is_cancel_requested(); ++i) std::this_thread::sleep_for(10ms);
        stopped = goal.is_cancel_requested();
        return control::FollowJointTrajectoryResult{};
      }, [](const control::FollowJointTrajectoryGoal&) { return true; });

  auto options = app("viz_web", 2);
  options.network.add_server("127.0.0.1", arm.peer_network()->port());
  options.network.add_server("127.0.0.1", phones.peer_network()->port());
  srf_engine::Context viz(options);
  openarm_srf::viz::ArmTeleop teleop(viz, openarm_srf::ArmsConfig(Json::parse(R"({"controllers": {"left": ["joint"]}})").value()), nullptr);
  srf_viz::web::WebRpc rpc(viz);
  openarm_srf::viz::ArmTeleopRpc teleop_rpc(teleop);
  teleop_rpc.add_to(rpc);
  rpc.start();
  for (int i = 0; i < 500 && viz.services().owners("left/follow_joint_trajectory/cancel_goal").empty(); ++i) std::this_thread::sleep_for(10ms);

  // 다른 쪽 (run-move.sh) 이 보낸 목표
  srf_engine::ActionClient<control::FollowJointTrajectoryGoal, control::FollowJointTrajectoryFeedback, control::FollowJointTrajectoryResult> mover(arm, "left/follow_joint_trajectory");
  CHECK(mover.send_goal(control::FollowJointTrajectoryGoal{})->accepted());
  const auto reply = call(rpc, "openarm/stop", R"({"page":"a"})", "phones");
  CHECK(!reply.contains("error"));
  for (int i = 0; i < 200 && !stopped; ++i) std::this_thread::sleep_for(10ms);
  CHECK(stopped);
  rpc.shutdown();
}

namespace {

// 팔 하나와 웹 화면 둘 (a, b). 화면은 부를 때만 살아 있다
struct Pages {
  openarm::testing::FakeArm arm;
  srf_engine::Context viz{arm.viewer("viz_web")};
  openarm_srf::viz::ArmTeleop teleop{viz, arm.config(), nullptr};
  openarm_srf::viz::ArmTeleopRpc teleop_rpc{teleop};
  srf_viz::web::WebRpc rpc{viz};

  Pages() {
    teleop_rpc.add_to(rpc);
    rpc.start();
    CHECK(until("a", "tick", "", [this](const Json&) { return teleop.states().of(srf_engine::net::app_named("arm")).count > 0 && !viz.services().owners("left/follow_joint_trajectory/send_goal").empty(); }));
    CHECK(until("a", "start", "", [](const Json& now) { return now["driving"].as_bool(); }));
  }
  ~Pages() { rpc.shutdown(); }
  Json ask(const std::string& page, const std::string& what, const std::string& more = "") {
    arm.publish();
    return call(rpc, "openarm/" + what, R"({"page":")" + page + "\"" + more + "}", "arm")["result"];
  }
  // what 을 한 번 부르고, 될 때까지 tick
  template <class Done>
  bool until(const std::string& page, const std::string& what, const std::string& more, Done done, std::chrono::milliseconds longest = 5s) {
    auto now = ask(page, what, more);
    for (const auto end = std::chrono::steady_clock::now() + longest; std::chrono::steady_clock::now() < end; std::this_thread::sleep_for(50ms), now = ask(page, "tick"))
      if (done(now)) return true;
    return false;
  }
};

}  // namespace

SRF_TEST(web_page_moves_the_arm_and_a_closed_page_stops_it) {
  Pages f;
  CHECK(f.until("a", "slide", R"(,"goals":{"joint":1.0,"other":null})", [&f](const Json& now) { return now["goals"]["joint"].as_double() == 1.0 && f.arm.at() > 0.1; }));
  std::this_thread::sleep_for(1500ms);  // 아무도 안 부른다
  const double at = f.arm.at();
  CHECK(at < 0.9);
  std::this_thread::sleep_for(300ms);
  CHECK(std::abs(f.arm.at() - at) < 0.001);
  CHECK(!f.until("a", "tick", "", [&](const Json& now) { return now["driving"].as_bool() || std::abs(f.arm.at() - at) > 0.02; }, 1s));  // 돌아와도 저절로 이어 가지 않는다
}

SRF_TEST(web_page_lets_go_only_while_it_is_there) {
  Pages f;
  f.ask("a", "torque", R"(,"on":false,"joint":"joint")");  // 늦게 닿았다: 부탁한 화면은 벌써 실패로 알고 더 안 부른다
  std::this_thread::sleep_for(1500ms);
  CHECK(f.arm.torque());
  CHECK(!f.until("a", "tick", "", [&f](const Json&) { return !f.arm.torque(); }, 1s));
  CHECK(f.until("a", "torque", R"(,"on":false,"joint":"joint")", [&f](const Json&) { return !f.arm.torque(); }));
}

SRF_TEST(web_page_that_takes_the_arms_stops_the_other_page) {
  Pages f;
  CHECK(f.until("b", "start", "", [](const Json& now) { return now["driving"].as_bool(); }));
  CHECK(f.until("a", "slide", R"(,"goals":{"joint":1.0})", [](const Json& now) { return !now["driving"].as_bool() && !now["note"].as_string().empty(); }));
  CHECK(f.arm.at() == 0.0);
  CHECK(f.ask("b", "tick")["driving"].as_bool());
}
