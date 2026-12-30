// Qt 관제 패널의 단추가 관제의 제 서비스를 부르고, 답을 그대로 말한다
#include <QApplication>
#include <QCoreApplication>
#include <QLabel>
#include <QPushButton>

#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "qt/fleet/fleet_panel.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
namespace msgs = srf_engine::msgs;

SRF_TEST(the_buttons_of_the_fleet_panel_ask_the_dispatcher) {
  qputenv("QT_QPA_PLATFORM", "offscreen");
  int argc = 1;
  char name[] = "test", *argv[] = {name, nullptr};
  QApplication application(argc, argv);

  srf_engine::Context context;
  srf_engine::Node node(context, "dispatcher");
  std::mutex mutex;
  std::vector<std::string> asked;
  const auto note = [&](const std::string& what) {
    std::lock_guard<std::mutex> lock(mutex);
    asked.push_back(what);
  };
  // 이 App 의 관제 노릇
  node.create_service<msgs::TriggerRequest, msgs::String>("dispatcher/status", [](const msgs::TriggerRequest&) {
    return msgs::String{R"({"robots":[{"key":"A","name":"pak","state":"ready","traffic":{"at":"home1","waiting":"a_text_that_is_much_wider_than_the_panel_and_has_no_place_to_break_at_all_so_that_it_would_push_the_buttons_out"}},{"key":"B","name":"pa23","state":"waiting","traffic":null}],"map":"m"})"};
  });
  node.create_service<msgs::String, msgs::TriggerResponse>("dispatcher/run", [&](const msgs::String& request) { return note("run " + request.data), msgs::TriggerResponse{false, "pak is not ready"}; });
  node.create_service<msgs::TriggerRequest, msgs::TriggerResponse>("dispatcher/go_home", [&](const msgs::TriggerRequest&) { return note("go_home"), msgs::TriggerResponse{true, ""}; });
  node.create_service<msgs::TriggerRequest, msgs::TriggerResponse>("dispatcher/stop", [&](const msgs::TriggerRequest&) { return note("stop"), msgs::TriggerResponse{true, ""}; });

  multi_control::FleetPanel panel{multi_control::FleetClient(context, srf_engine::net::app_id(context.id()))};
  const int width = panel.minimumSizeHint().width();
  panel.show();
  const auto says = [&](const QString& words) {
    for (int i = 0; i < 300; ++i) {
      QCoreApplication::processEvents();
      for (const auto* label : panel.findChildren<QLabel*>())
        if (label->text().contains(words)) return true;
      std::this_thread::sleep_for(10ms);
    }
    return false;
  };
  CHECK(says("A pak"));
  CHECK(says("B pa23"));  // 안 붙은 로봇도 보인다
  CHECK_EQ(width, panel.minimumSizeHint().width());  // 넓은 표가 멈추기 단추를 오른쪽 칸 밖으로 밀지 않는다
  const auto buttons = panel.findChildren<QPushButton*>();
  CHECK_EQ(4, static_cast<int>(buttons.size()));  // 계획 · 시작 · 홈으로 · 멈추기 차례
  buttons[1]->click();
  CHECK(says("pak is not ready"));
  buttons[3]->click();
  buttons[2]->click();
  for (int i = 0; i < 100; ++i) QCoreApplication::processEvents(), std::this_thread::sleep_for(5ms);
  std::lock_guard<std::mutex> lock(mutex);
  CHECK_EQ(std::size_t{3}, asked.size());
  CHECK(asked.at(0).rfind("run ", 0) == 0 && asked.at(0).find("reassign") != std::string::npos);
  CHECK((asked.at(1) == "stop") != (asked.at(2) == "stop"));
  CHECK((asked.at(1) == "go_home") != (asked.at(2) == "go_home"));
}
