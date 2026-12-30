#pragma once
#include <QString>
#include <QWidget>

#include <functional>

#include "core/fleet_client.hpp"

class QComboBox;
class QLabel;
class QPushButton;
class QSpinBox;

namespace multi_control {

// 계획 · 시작 · 홈으로 · 멈추기와, 0.5 초마다 물은 로봇 · 계획 · 진행. 부르는 일은 모두 작업 스레드에서
class FleetPanel final : public QWidget {
 public:
  explicit FleetPanel(FleetClient fleet, QWidget* parent = nullptr);

 private:
  using Text = std::function<QString()>;  // 언어가 바뀌면 다시 쓴다

  void ask_status();
  void show_plan_of_choice();
  void command(srf_engine::msgs::TriggerResponse (FleetClient::*what)() const, const char* done, const char* failed);  // 글의 키
  void start();
  void after(const srf_engine::msgs::TriggerResponse* reply, const std::string& error, const char* done, const char* failed);
  void answer(Text text, bool bad = false);
  void draw();

  FleetClient fleet_;
  srf_engine::Json status_, plan_;  // 마지막으로 받은 것 (없으면 null)
  Text said_;
  bool said_bad_ = false, asking_ = false, reached_ = true;
  QComboBox* policy_ = nullptr;
  QSpinBox* handoff_ = nullptr;
  QPushButton* start_ = nullptr;
  QLabel *message_ = nullptr, *robots_ = nullptr, *plan_title_ = nullptr, *jobs_ = nullptr, *run_ = nullptr;
};

}  // namespace multi_control
