// 화면의 "폰으로 팔 움직이기" (viz/core/phone_teleop_model): 켜기 · 끄기 · 안 된 까닭 · 빠르기 · 폰의 IMU · 소식이 끊기면 모른다고 하기. ./run-tests.sh
#include <atomic>
#include <chrono>
#include <string>
#include <thread>

#include "core/arm_teleop.hpp"
#include "srf_engine/lifecycle/lifecycle_node.hpp"
#include "test_framework.hpp"
#include "tests/fake_arm.hpp"
#include "viz/core/phone_teleop_model.hpp"

using namespace std::chrono_literals;

namespace {

class PhoneNode final : public srf_engine::LifecycleNode {
 public:
  explicit PhoneNode(srf_engine::Context& context) : LifecycleNode(context, openarm::PhoneTeleopModel::kNode, {{"autostart_node", false}}) {
    speed = declare_parameter<double>("max_speed", 0.8, [](double value) { return value <= 1.5; });
    autostart();
    configure();
  }
  ~PhoneNode() override { shutdown(); }

  void say(const std::string& step) {
    srf_engine::msgs::DiagnosticStatus status;
    status.name = openarm::PhoneTeleopModel::kStatus;
    status.message = get_current_state().label + ": the reason";
    status.values = {{"state", get_current_state().label}, {"max_speed", std::to_string(speed.value())}, {"max_speed_limit", "1.98"}, {"iphone_left/calibration", step}, {"iphone_left/turned", "12"}, {"iphone_right/waiting", "true"}};
    srf_engine::msgs::DiagnosticArray said;
    said.status = {status};
    publish("diagnostics", said, srf_engine::QOS_DIAGNOSTICS);
  }

  srf_engine::Parameter<double> speed;
  std::atomic<bool> refuses{false};
  std::atomic<int> slow_ms{0};  // 끄는 데 걸리는 때

 protected:
  CallbackReturn on_activate(const State&) override {
    if (!refuses) return CallbackReturn::SUCCESS;
    set_reason("no joint_states from the arms");
    return CallbackReturn::FAILURE;
  }
  CallbackReturn on_deactivate(const State&) override {
    std::this_thread::sleep_for(std::chrono::milliseconds(slow_ms));
    return CallbackReturn::SUCCESS;
  }
};

}  // namespace

SRF_TEST(phone_teleop_model_starts_stops_and_says_why_not) {
  openarm::testing::FakeArm arm;
  PhoneNode node(arm.context);
  auto screen = arm.viewer("viz");
  screen.lang = {std::string(OPENARM_LANG)};  // 화면의 글 (앱은 app.yaml 의 lang 으로 받는다)
  srf_engine::Context viz(screen);
  srf_engine::LifecycleServiceClient client(viz, openarm::PhoneTeleopModel::kNode);
  const auto config = srf_engine::Json::parse(R"({"arms": {"iphone_left": {"controller": "left_joint_trajectory_controller"}, "iphone_right": {"controller": "right_joint_trajectory_controller"}}})").value();
  openarm::PhoneTeleopModel model(viz, openarm::PhoneTeleopModel::phones_of(config), client);
  model.follow("arm", srf_engine::net::app_named("arm"));
  CHECK(model.phones().size() == 2 && model.phones()[0].side == "left" && model.phones()[1].side == "right");
  CHECK(!model.can_start());  // 아직 아무 말도 못 들었다
  std::string step = "-";
  bool talks = true;
  const auto until = [&](auto done, std::chrono::milliseconds longest = 8s) {
    for (const auto end = std::chrono::steady_clock::now() + longest; std::chrono::steady_clock::now() < end; std::this_thread::sleep_for(20ms)) {
      if (talks) {
        node.say(step);
        arm.context.topics().publish("iphone_left/imu/data", srf_engine::msgs::Imu{}, srf_engine::QOS_SENSOR_DATA);
      }
      model.tick();
      if (done()) return true;
    }
    return false;
  };
  const auto active = [&] { return node.get_current_state().label == "active"; };

  CHECK(until([&] { return model.can_start(); }));
  CHECK(model.problem() == "the reason");
  CHECK(until([&] { return model.phones()[0].imu.has_value() && model.phones()[0].hz > 0.0; }));
  CHECK(!model.phones()[1].imu);

  node.refuses = true;
  model.start();
  CHECK(!model.can_start());  // 답을 기다린다
  CHECK(until([&] { return model.can_start() && model.problem().find("no joint_states") != std::string::npos; }));
  CHECK(!until([&] { return model.problem().find("no joint_states") == std::string::npos; }, 500ms));  // 노드의 다음 말이 지우지 않는다
  node.refuses = false;
  step = "raise";
  model.start();
  CHECK(until([&] { return active() && !model.can_start() && model.phones()[0].step == "raise"; }));
  const auto learning = model.state().text;
  step = "done";
  CHECK(until([&] { return model.phones()[0].step == "done"; }));
  CHECK(model.state().text != learning && model.state().tone == srf_viz::core::Tone::Good);
  CHECK(model.phones()[1].waiting && model.problem().find("no joint_states") == std::string::npos);
  CHECK(model.phones()[0].turned == "12");

  CHECK(model.dials()[1].most == 1.98 && !model.dials()[0].value);
  model.set(1, 1.2);
  CHECK(until([&] { return node.speed.value() == 1.2 && model.dials()[1].sending == 0; }));
  model.set(1, 1.8);  // 노드가 거절한다
  CHECK(until([&] { return model.dials()[1].sending == 0 && model.dials()[1].value == 1.2; }));
  CHECK(node.speed.value() == 1.2 && !model.problem().empty());

  model.follow("another", srf_engine::net::app_named("another"));  // 다른 App 을 보면서 멈춰도 팔은 선다
  CHECK(!model.can_start() && !model.phones()[0].imu);
  model.stop();
  CHECK(until([&] { return !active(); }));
  model.follow("arm", srf_engine::net::app_named("arm"));
  CHECK(until([&] { return model.can_start(); }));

  model.start(), model.stop();  // 거의 같이 눌렀다: 끄기가 이긴다
  CHECK(!until([&] { return false; }, 500ms));
  CHECK(!active());
  talks = false;
  CHECK(until([&] { return !model.can_start() && !model.phones()[0].imu; }, 5s));
  CHECK(model.state().tone == srf_viz::core::Tone::Error);
}

// "팔 멈추기" 는 폰을 따라가는 노드도 끈다: 폰의 걸음은 짧아 목표를 취소하는 것만으로는 팔이 다시 간다
SRF_TEST(stopping_the_arms_switches_the_phone_node_off) {
  openarm::testing::FakeArm arm;
  PhoneNode node(arm.context);
  srf_engine::Context viz(arm.viewer("viz"));
  srf_engine::LifecycleServiceClient client(viz, openarm::PhoneTeleopModel::kNode);
  openarm_srf::viz::ArmTeleop teleop(viz, arm.config(), nullptr, &client);
  for (int i = 0; i < 400 && (!client.connected() || viz.services().owners("left/follow_joint_trajectory/cancel_goal").empty()); ++i) std::this_thread::sleep_for(20ms);
  CHECK_EQ(std::string(), client.activate());
  CHECK(node.get_current_state().label == "active");
  CHECK_EQ(std::string(), teleop.stop());
  CHECK(node.get_current_state().label == "inactive");
}

SRF_TEST(phones_stop_in_every_app_at_once) {
  openarm::testing::FakeArm one, two;
  PhoneNode first(one.context), second(two.context);
  auto options = one.viewer("viz");
  options.network.add_server("127.0.0.1", two.context.peer_network()->port());
  srf_engine::Context viz(options);
  srf_engine::LifecycleServiceClient client(viz, openarm::PhoneTeleopModel::kNode);
  for (int i = 0; i < 400 && viz.services().owners(std::string(openarm::PhoneTeleopModel::kNode) + "/change_state").size() < 2; ++i) std::this_thread::sleep_for(20ms);
  CHECK(first.activate() && second.activate());
  first.slow_ms = second.slow_ms = 1000;
  const auto begin = std::chrono::steady_clock::now();
  CHECK(client.deactivate_everywhere().empty());
  CHECK(std::chrono::steady_clock::now() - begin < 1800ms);
  CHECK(first.get_current_state().label == "inactive" && second.get_current_state().label == "inactive");
  first.slow_ms = second.slow_ms = 0;
}
