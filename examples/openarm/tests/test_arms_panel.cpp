// Qt 의 OpenArm 칸 (viz/qt), 창 없이: 보이는 것, 막대 · 값 적기, 바퀴, 토크 두 번 누르기, 칸을 떠나면 서기. ./run-tests.sh
#include <QApplication>
#include <QDoubleSpinBox>
#include <QKeyEvent>
#include <QLineEdit>
#include <QPushButton>
#include <QSlider>
#include <QWheelEvent>

#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <thread>

#include "core/arms_model.hpp"
#include "qt/arms_panel.hpp"
#include "srf_viz/core/queue_dispatcher.hpp"
#include "srf_viz/qt/translator.hpp"
#include "test_framework.hpp"
#include "tests/fake_arm.hpp"

using namespace std::chrono_literals;

SRF_TEST(arms_panel_shows_and_moves_the_arm) {
  qputenv("QT_QPA_PLATFORM", "offscreen");
  int argc = 1;
  char name[] = "test";
  char* argv[] = {name, nullptr};
  QApplication application(argc, argv);
  srf_viz::qt::Translator::install();

  openarm::testing::FakeArm arm("openarm_left_joint1");
  srf_engine::Context viz(arm.viewer("viz_qt"));
  const auto arms = arm.config();
  srf_viz::core::QueueDispatcher screen;
  openarm_srf::viz::ArmsModel model(viz, arms, nullptr, screen);
  model.follow("arm", srf_engine::net::app_named("arm"));
  openarm_srf::viz::ArmsPanel panel(model);
  panel.resize(380, 600);
  panel.show();
  const auto urdf = std::make_shared<const srf_engine::msgs::String>(srf_engine::msgs::String{openarm::testing::FakeArm::urdf("openarm_left_joint1")});
  const auto until = [&](auto done, std::chrono::milliseconds longest = 8s) {
    for (const auto end = std::chrono::steady_clock::now() + longest; std::chrono::steady_clock::now() < end; std::this_thread::sleep_for(20ms)) {
      srf_engine::msgs::JointState state;
      state.name = {"openarm_left_joint1"}, state.position = {arm.at()}, state.effort = {9.5};
      srf_engine::msgs::DiagnosticStatus status;
      status.values = {{"state", "active"}, {"openarm_left_joint1/torque", arm.torque() ? "on" : "off"}};
      screen.drain();
      model.hear(std::make_shared<const srf_engine::msgs::JointState>(state), urdf);
      model.status(status);
      model.tick();
      panel.refresh();
      QApplication::processEvents();
      if (done()) return true;
    }
    return false;
  };
  CHECK(until([&] { return panel.findChild<QSlider*>() != nullptr && !viz.services().owners("left/follow_joint_trajectory/send_goal").empty(); }));
  (void)until([] { return false; }, 300ms);
  auto* slider = panel.findChild<QSlider*>();
  auto* value = panel.findChild<QDoubleSpinBox*>();
  auto* move = panel.findChild<QPushButton*>("openarmMove");
  CHECK(!slider->isEnabled() && value->isReadOnly());  // "팔 움직이기" 를 켜야

  move->click();
  CHECK(until([&] { return model.mover().driving(); }) && until([&] { return slider->isEnabled(); }));
  QWheelEvent wheel(QPointF(5, 5), slider->mapToGlobal(QPointF(5, 5)), QPoint(), QPoint(0, 120), Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
  QApplication::sendEvent(slider, &wheel);
  QApplication::sendEvent(value, &wheel);
  CHECK(!model.mover().goal("openarm_left_joint1"));  // 칸을 내리는 바퀴는 팔을 안 움직인다

  slider->setValue(60);  // 6.0°
  CHECK(until([&] { return std::abs(arm.at() - 6.0 / 57.2958) < 0.002; }));
  CHECK(until([&] { return std::abs(value->value() - 6.0) < 0.11; }));
  auto* words = value->findChild<QLineEdit*>();
  const auto write = [&](const char* text) {
    value->setFocus();
    words->selectAll();
    for (const char* c = text; *c != 0; ++c) {
      QKeyEvent key(QEvent::KeyPress, 0, Qt::NoModifier, QString(*c));
      QApplication::sendEvent(value, &key);
    }
  };
  CHECK(until([&] { return !model.mover().goal("openarm_left_joint1"); }));
  write("40");
  CHECK(!until([&] { return model.mover().goal("openarm_left_joint1").has_value(); }, 400ms));
  CHECK(words->isModified());
  panel.findChild<QPushButton*>("openarmMove")->setFocus();  // 적다 말고 다른 단추를 눌렀다
  CHECK(!until([&] { return model.mover().goal("openarm_left_joint1").has_value(); }, 400ms));
  CHECK(std::abs(value->value() - 6.0) < 0.11 && words->text().startsWith("6.0"));
  write("50");
  QKeyEvent enter(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier);
  QApplication::sendEvent(value, &enter);
  CHECK(until([&] { return arm.at() > 0.3; }));
  panel.hide();  // 다른 탭으로 갔다
  CHECK(!model.mover().driving());
  CHECK(until([&] { return arm.cancelled() > 0; }));
  panel.show();

  QPushButton* torque = nullptr;  // 그 관절의 것
  CHECK(until([&] {
    for (auto* one : panel.findChildren<QPushButton*>()) if (one->text() == QObject::tr("openarm-srf.arms.torque_on")) torque = one;
    return torque != nullptr;
  }));
  torque->click();
  torque->click();  // 두 번 딸깍: 한 번 누른 것이다
  CHECK(!until([&] { return !arm.torque(); }, 600ms));
  torque->click();
  CHECK(until([&] { return !arm.torque(); }));
}
