// 터미널의 OpenArm 화면 (viz/tui): 보이는 것과 키. ./run-tests.sh
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/testing/tui_driver.hpp"
#include "test_framework.hpp"
#include "tests/fake_arm.hpp"
#include "tui/openarm_plugin.hpp"

using namespace std::chrono_literals;

SRF_TEST(arms_page_shows_and_moves_the_arm) {
  openarm::testing::FakeArm arm("openarm_left_joint1");
  srf_engine::Context viz(arm.viewer("viz_tui"));
  const auto arms = arm.config();
  srf_viz::tui::App app(viz, {.title = "t"});
  app.install(std::make_unique<openarm_srf::viz::OpenArmTuiPlugin>(arms, nullptr));
  srf_viz::tui::TuiDriver drive(app, 150, 40);
  const auto until = [&](auto done, std::chrono::milliseconds longest = 8s) {
    for (const auto end = std::chrono::steady_clock::now() + longest; std::chrono::steady_clock::now() < end; std::this_thread::sleep_for(30ms)) {
      arm.publish();
      drive.draw();
      if (done()) return true;
    }
    return false;
  };
  CHECK(until([&] { return drive.shows("joint1") && drive.shows("9.50 N·m") && drive.shows("0.0°"); }));  // 켜면 바로 이 화면
  CHECK(until([&] { return !viz.services().owners("left/follow_joint_trajectory/send_goal").empty(); }));
  std::this_thread::sleep_for(300ms);

  drive.press("right");
  CHECK(drive.shows("Movethearms"));  // 여러 줄로 나뉘는 글은 낱말 사이가 빈 칸이라 붙어 읽힌다. 꺼져 있으면 까닭을 말하고 안 움직인다
  CHECK(arm.at() == 0.0);

  drive.press("m");
  CHECK(until([&] { return drive.shows("● on"); }));
  CHECK(!drive.shows("Movethearms"));
  drive.press("shift+right").press("right");  // 5 + 1°
  CHECK(until([&] { return std::abs(arm.at() - 6.0 / 57.2958) < 0.002; }));
  CHECK(until([&] { return drive.shows("6.0°"); }));

  drive.press("enter").press("ctrl+u").type("50").press("enter");  // 값 적기
  CHECK(until([&] { return arm.at() > 0.3; }));
  drive.press("]");
  drive.press("space");  // 오른쪽 칸을 접어도 선다
  CHECK(until([&] { return arm.cancelled() > 0; }));
  const double at = arm.at();
  CHECK(!until([&] { return std::abs(arm.at() - at) > 0.02; }, 1s));

  drive.press("]").press("t");  // 토크: 먼저 묻는다
  CHECK(drive.shows("limp"));
  drive.press("n");
  CHECK(!until([&] { return !arm.torque(); }, 500ms));
  drive.press("t").press("y");
  CHECK(until([&] { return !arm.torque(); }));
}
