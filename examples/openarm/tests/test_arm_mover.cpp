// Qt · 터미널의 "팔 움직이기" (openarm-srf/viz/core/arm_mover.hpp): 막대의 걸음, 멈추기, 화면이 멈추면 팔도 멈추기, 끊김, 다른 App 고르기. ./run-tests.sh
#include <chrono>
#include <cmath>
#include <map>
#include <string>
#include <thread>
#include <utility>

#include "core/arm_mover.hpp"
#include "srf_viz/core/queue_dispatcher.hpp"
#include "test_framework.hpp"
#include "tests/fake_arm.hpp"

namespace {

using namespace std::chrono_literals;

// 팔 하나 (fake_arm.hpp) 와 화면 하나
struct Fixture {
  openarm::testing::FakeArm arm;
  srf_engine::Context viz{arm.viewer("viz_tui")};
  srf_viz::core::QueueDispatcher screen;
  openarm_srf::viz::ArmTeleop teleop{viz, arm.config(), nullptr};
  openarm_srf::viz::ArmMover mover{teleop, screen};
  std::string told;
  srf_viz::core::Connection told_connection = mover.told.connect([this](const std::string& text) { told = text; });
  const std::map<std::string, openarm_srf::viz::JointLimits> limits{{"joint", {.linear = false, .lower = -1.0, .upper = 1.0, .effort = 10.0}}};
  bool hears = true;

  Fixture() {
    mover.follow(srf_engine::net::app_named("arm"));
    CHECK(until([this] { return !viz.services().owners("left/follow_joint_trajectory/send_goal").empty(); }));
    std::this_thread::sleep_for(300ms);
    mover.start();
    CHECK(until([this] { return mover.driving(); }));
  }
  template <class Done>
  bool until(Done done, std::chrono::milliseconds longest = 5s) {
    for (const auto end = std::chrono::steady_clock::now() + longest; std::chrono::steady_clock::now() < end; std::this_thread::sleep_for(20ms)) {
      screen.drain();
      if (hears) mover.hear({{"joint", arm.at()}}, limits);
      mover.tick();
      if (done()) return true;
    }
    return false;
  }
};

}  // namespace

SRF_TEST(arm_mover_walks_to_the_slider_in_steps) {
  Fixture f;
  f.mover.slide("joint", 5.0);  // 한계 (1.0) 까지만
  CHECK(f.mover.goal("joint") == 1.0);
  CHECK(f.until([&] { return !f.mover.goal("joint"); }));  // 다 왔다: 막대가 다시 팔을 따라간다
  CHECK(std::abs(f.arm.at() - 1.0) < 0.01);
  CHECK(f.arm.longest_step() < 0.3);  // 한 걸음 = 0.5 s 치
  CHECK(f.told.empty());
}

SRF_TEST(arm_mover_stops_and_forgets) {
  Fixture f;
  f.mover.slide("joint", 1.0);
  CHECK(f.until([&] { return f.arm.at() > 0.2; }));
  f.mover.halt();
  CHECK(!f.mover.driving() && !f.mover.goal("joint"));
  CHECK(f.until([&] { return f.arm.cancelled() > 0; }));
  const double at = f.arm.at();
  CHECK(!f.until([&] { return std::abs(f.arm.at() - at) > 0.02; }, 1s));
  f.mover.slide("joint", 1.0);  // 꺼져 있으면 아무것도
  CHECK(!f.mover.goal("joint"));
}

SRF_TEST(arm_stands_when_the_screen_hangs) {
  Fixture f;
  f.mover.slide("joint", 1.0);
  CHECK(f.until([&] { return f.arm.at() > 0.1; }));
  std::this_thread::sleep_for(1s);  // tick 이 없다
  const double at = f.arm.at();
  std::this_thread::sleep_for(500ms);
  CHECK(std::abs(f.arm.at() - at) < 0.001 && at < 0.9);
  CHECK(!f.until([&] { return std::abs(f.arm.at() - at) > 0.02; }, 1s));  // 화면이 돌아와도 저절로 이어 가지 않는다
  CHECK(!f.mover.driving() && !f.told.empty());
}

SRF_TEST(arm_mover_forgets_what_a_hung_screen_asked) {
  Fixture f;
  f.mover.torque(false, "joint");  // 팔을 세운 다음에 푼다
  std::this_thread::sleep_for(1500ms);
  CHECK(!f.until([&] { return !f.arm.torque(); }, 1s));
}

SRF_TEST(arm_mover_gives_up_when_the_arm_is_silent_or_refuses) {
  Fixture f;
  f.mover.slide("joint", 1.0);
  CHECK(f.until([&] { return f.arm.at() > 0.1; }));
  f.hears = false;
  CHECK(f.until([&] { return !f.mover.driving(); }));
  CHECK(!f.told.empty());
  f.hears = true;
  f.mover.start();
  CHECK(f.until([&] { return f.mover.driving(); }));
  f.arm.refuse(true);
  f.mover.slide("joint", -1.0);
  CHECK(f.until([&] { return !f.mover.goal("joint"); }));  // 막대는 끝났다: 풀려도 저절로 가지 않는다
  CHECK(!f.told.empty());
  f.arm.refuse(false);
  const double at = f.arm.at();
  CHECK(!f.until([&] { return std::abs(f.arm.at() - at) > 0.02; }, 1s));
}

SRF_TEST(arm_mover_halts_when_another_app_is_picked) {
  Fixture f;
  f.mover.slide("joint", 1.0);
  CHECK(f.until([&] { return f.arm.at() > 0.1; }));
  f.mover.follow(srf_engine::net::app_named("phones"));
  CHECK(!f.mover.driving() && !f.mover.goal("joint"));
  CHECK(f.until([&] { return f.arm.cancelled() > 0; }));
}

SRF_TEST(arm_mover_lets_go_only_after_it_halted) {
  Fixture f;
  f.mover.slide("joint", 1.0);
  CHECK(f.until([&] { return f.arm.at() > 0.1; }));
  f.mover.torque(false, "joint");
  CHECK(!f.mover.driving());
  CHECK(f.until([&] { return !f.arm.torque(); }));
  CHECK(f.arm.cancelled() > 0);
}

SRF_TEST(arm_mover_does_not_let_go_of_the_arm_of_another_app) {
  Fixture f;
  f.mover.torque(false, "joint");
  f.mover.follow(srf_engine::net::app_named("other"));  // 멈추기의 답이 오기 전에
  f.mover.follow(srf_engine::net::app_named("arm"));
  CHECK(!f.until([&] { return !f.arm.torque(); }, 1s));
}

SRF_TEST(arm_mover_does_not_start_after_the_screen_left) {
  Fixture f;
  f.mover.halt();
  CHECK(f.until([&] { return !f.mover.driving(); }));
  f.mover.home();
  f.mover.leave();  // 켜 달라고 한 답이 오기 전에
  CHECK(!f.until([&] { return f.mover.driving(); }, 1s));
}
