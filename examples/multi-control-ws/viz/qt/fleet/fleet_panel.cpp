#include "qt/fleet/fleet_panel.hpp"

#include <QComboBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QStringList>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <optional>
#include <utility>

#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/background.hpp"
#include "srf_viz/qt/translator.hpp"

namespace multi_control {

using srf_engine::Json;
using srf_viz::i18n::text;
using srf_viz::i18n::tr_later;
using srf_viz::qt::run_in_background;
using srf_viz::qt::say;
using Reply = srf_engine::msgs::TriggerResponse;

namespace {

// 웹 Fleet.ts 의 .ok · .bad · .wait · .muted
constexpr char kOk[] = "#44cc99", kBad[] = "#ee6666", kWait[] = "#ddbb44", kMuted[] = "#7f8ea3";

QString q(const std::string& words) { return QString::fromStdString(words); }
QString q(const Json& value) { return q(value.as_string()); }
// 관제가 주는 까닭은 영어 "글: 값" 이다: 글만 옮긴다 (웹 Fleet.ts 의 told)
QString told(const std::string& words) {
  const auto at = words.find(": ");
  return q(at == std::string::npos ? srf_viz::i18n::tr(words.c_str()) : srf_viz::i18n::tr(words.substr(0, at).c_str()) + words.substr(at));
}
QString seconds(double value) { return "+" + QString::number(value, 'f', 1); }

QString cell(const QString& words, const char* color = nullptr) {
  return QString("<td style='border-bottom:1px solid #1f2a3a;%1'>%2</td>").arg(color == nullptr ? QString() : QString("color:%1").arg(color), words.toHtmlEscaped());
}
QString table(const QStringList& names, const QStringList& rows) {
  QString head;
  for (const auto& name : names) head += QString("<td style='border-bottom:1px solid #1f2a3a;color:%1'>%2</td>").arg(kMuted, name.toHtmlEscaped());
  return "<table width='100%' cellspacing='0' cellpadding='3'><tr>" + head + "</tr><tr>" + rows.join("</tr><tr>") + "</tr></table>";
}

struct State {
  const char* name;
  const char* label;
  const char* color;
};
constexpr State kStates[] = {{"waiting", tr_later("multi-control-ws.fleet.not_connected"), kWait},
                             {"map", tr_later("multi-control-ws.fleet.sending_the_map"), kWait},
                             {"ready", tr_later("multi-control-ws.fleet.ready"), kOk},
                             {"error", tr_later("multi-control-ws.fleet.error"), kBad}};

QString robot_row(const Json& robot) {
  const std::string name = robot["state"].as_string();
  const auto state = std::find_if(std::begin(kStates), std::end(kStates), [&](const State& one) { return name == one.name; });
  const Json& traffic = robot["traffic"];  // null: 아직 안 붙었다
  const QString at = q(traffic["at"]), heading = q(traffic["heading"]), order = q(traffic["order"]);
  const std::string waiting = traffic["waiting"].as_string();
  QStringList held;
  if (traffic["mutexes"].is_array())
    for (const auto& one : traffic["mutexes"].as_array()) held << q(one);
  return cell(q(robot["key"]) + " " + q(robot["name"])) + (state == std::end(kStates) ? cell(q(name), kWait) : cell(QObject::tr(state->label), state->color)) +
         cell(at.isEmpty() ? "-" : heading.isEmpty() ? at : at + " → " + heading) + cell(order.isEmpty() ? "-" : order + " → " + q(traffic["goal"])) +
         (waiting.empty() ? cell(held.isEmpty() ? QString() : q(text("multi-control-ws.fleet.shared", held.join(' ').toStdString())), kMuted) : cell(told(waiting), kWait));
}

QString job_row(const Json& job, const Json& run) {
  const auto real = [&](const char* times) {
    const Json& at = run[times][job["order"].as_string()];
    return at.is_number() ? seconds(at.as_double()) : QString("-");
  };
  const QString arrived = real("arrived");
  return cell(q(job["order"])) + cell(q(job["robot"])) + cell(q(job["goal"])) + cell("+" + QString::number(job["release"].as_double()) + " · " + real("sent")) +
         cell(seconds(job["predicted"].as_double()) + " · " + arrived, arrived == "-" ? nullptr : kOk);
}

QLabel* line(QVBoxLayout* into, const char* color = nullptr) {
  auto* label = new QLabel;
  label->setWordWrap(true);
  QSizePolicy policy(QSizePolicy::Ignored, QSizePolicy::Preferred);  // 넓은 표가 패널을 넓혀 멈추기 단추를 화면 밖으로 밀지 않게
  policy.setHeightForWidth(true);
  label->setSizePolicy(policy);
  if (color != nullptr) label->setStyleSheet(QString("color: %1").arg(color));
  into->addWidget(label);
  return label;
}

}  // namespace

FleetPanel::FleetPanel(FleetClient fleet, QWidget* parent) : QWidget(parent), fleet_(std::move(fleet)) {
  auto* lines = new QVBoxLayout(this);
  lines->setSpacing(6);
  auto* controls = new QHBoxLayout;
  controls->setSpacing(6);
  policy_ = new QComboBox(this);
  for (const char* policy : {"reassign", "keep"}) policy_->addItem(QString(), policy);
  auto* handover = say(new QLabel(this), "multi-control-ws.fleet.handover_s");
  handover->setStyleSheet(QString("color: %1").arg(kMuted));
  handoff_ = new QSpinBox(this);
  handoff_->setRange(0, 60);
  handoff_->setValue(3);
  controls->addWidget(policy_);
  controls->addWidget(handover);
  controls->addWidget(handoff_);
  controls->addStretch(1);
  lines->addLayout(controls);

  auto* buttons = new QHBoxLayout;
  buttons->setSpacing(6);
  const auto button = [&](const char* label, auto press) {
    auto* one = say(new QPushButton(this), label);
    buttons->addWidget(one, 1);
    connect(one, &QPushButton::clicked, this, press);
    return one;
  };
  button(tr_later("multi-control-ws.fleet.show_the_plan"), [this] { show_plan_of_choice(); });
  start_ = button(tr_later("multi-control-ws.fleet.start_the_mission"), [this] { start(); });
  button(tr_later("multi-control-ws.fleet.go_home"), [this] { command(&FleetClient::go_home, tr_later("multi-control-ws.fleet.all_robots_are_on_the"), tr_later("multi-control-ws.common.not_sent_home")); });
  button(tr_later("multi-control-ws.fleet.stop"), [this] { command(&FleetClient::stop, tr_later("multi-control-ws.fleet.stopped_the_orders_left_are"), tr_later("multi-control-ws.fleet.not_stopped")); });
  lines->addLayout(buttons);

  message_ = line(lines);
  say(line(lines, kMuted), "multi-control-ws.fleet.robots");
  robots_ = line(lines);
  plan_title_ = line(lines, kMuted);
  jobs_ = line(lines);
  run_ = line(lines);
  lines->addStretch(1);
  srf_viz::qt::on_language(this, [this] {
    policy_->setItemText(0, QObject::tr("multi-control-ws.fleet.reassign"));
    policy_->setItemText(1, QObject::tr("multi-control-ws.fleet.keep_the_robot"));
    draw();
  });

  auto* timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, &FleetPanel::ask_status);
  timer->start(500);
}

void FleetPanel::ask_status() {
  if (asking_ || !isVisible()) return;
  asking_ = true;
  run_in_background(this, [fleet = fleet_] { return fleet.status(); }, [this](std::optional<Json> status, const std::string& error) {
    asking_ = false;
    if (status) {
      if (!reached_) said_ = nullptr;  // 닿지 않던 까닭은 이제 아니다
      if (const Json& run = std::as_const(*status)["run"]; run.is_object()) plan_ = run["plan"];
    } else if (reached_ || !said_) {
      answer([error] { return told(error); }, true);
    }
    reached_ = status.has_value();
    status_ = status ? std::move(*status) : Json();  // 낡은 것을 지금 것처럼 보이지 않는다
    draw();
  });
}

void FleetPanel::show_plan_of_choice() {
  run_in_background(this, [fleet = fleet_, policy = policy_->currentData().toString().toStdString(), handoff = handoff_->value()] { return fleet.plan(policy, handoff); },
                    [this](std::optional<Json> plan, const std::string& error) {
                      if (!plan) return answer([error] { return told(error); }, true);
                      plan_ = std::move(*plan);
                      answer([plan = plan_] {
                        return q(text("multi-control-ws.fleet.plan_handover_s_j17", plan["policy"].as_string(), QString::number(plan["handoff"].as_double()).toStdString(), plan["owner"].as_string()));
                      });
                    });
}

void FleetPanel::start() {
  start_->setEnabled(false);  // 답이 올 때까지 한 번만
  run_in_background(this, [fleet = fleet_, policy = policy_->currentData().toString().toStdString(), handoff = handoff_->value()] { return fleet.run(policy, handoff); },
                    [this](std::optional<Reply> reply, const std::string& error) {
                      start_->setEnabled(true);
                      after(reply ? &*reply : nullptr, error, tr_later("multi-control-ws.fleet.mission_started"), tr_later("multi-control-ws.fleet.not_started"));
                    });
}

void FleetPanel::command(Reply (FleetClient::*what)() const, const char* done, const char* failed) {
  run_in_background(this, [fleet = fleet_, what] { return (fleet.*what)(); },
                    [this, done, failed](std::optional<Reply> reply, const std::string& error) { after(reply ? &*reply : nullptr, error, done, failed); });
}

void FleetPanel::after(const Reply* reply, const std::string& error, const char* done, const char* failed) {
  if (reply != nullptr && reply->success) return answer([done] { return QObject::tr(done); });
  if (reply != nullptr && !reply->message.empty()) return answer([why = reply->message] { return told(why); }, true);
  answer([failed, error] { return QObject::tr(failed) + (error.empty() ? QString() : ": " + told(error)); }, true);
}

void FleetPanel::answer(Text text, bool bad) {
  said_ = std::move(text), said_bad_ = bad;
  draw();
}

void FleetPanel::draw() {
  const Json &status = status_, &plan = plan_;  // 상수로 읽는다: 없는 키가 새로 생기지 않게
  const auto show = [](QLabel* label, const QString& words) {
    if (label->text() != words) label->setText(words);
    label->setVisible(!words.isEmpty());
  };
  message_->setStyleSheet(QString("color: %1").arg(said_bad_ ? kBad : kMuted));
  show(message_, said_ ? said_() : QString());

  QStringList rows, about;
  if (status["robots"].is_array())
    for (const auto& robot : status["robots"].as_array()) {
      rows << robot_row(robot);
      if (!robot["detail"].as_string().empty()) about << q(robot["name"]) + ": " + told(robot["detail"].as_string());
    }
  show(robots_, table({QObject::tr("multi-control-ws.fleet.robot"), QObject::tr("multi-control-ws.fleet.state"), QObject::tr("multi-control-ws.fleet.vertex_next"), QObject::tr("multi-control-ws.fleet.order"),
                       QObject::tr("multi-control-ws.fleet.traffic")}, rows));
  robots_->setToolTip(about.join('\n'));

  const Json& run = status["run"];
  if (!plan.is_object()) return show(plan_title_, {}), show(jobs_, {}), show(run_, {});
  show(plan_title_, q(text("multi-control-ws.fleet.plan_handover_s_j17_last", plan["policy"].as_string(), QString::number(plan["handoff"].as_double()).toStdString(), plan["owner"].as_string(),
                           QString::number(plan["predicted_last"].as_double(), 'f', 1).toStdString())));
  rows.clear();
  if (plan["jobs"].is_array())
    for (const auto& job : plan["jobs"].as_array()) rows << job_row(job, run);
  show(jobs_, table({QObject::tr("multi-control-ws.fleet.order"), QObject::tr("multi-control-ws.fleet.robot"), QObject::tr("multi-control-ws.fleet.destination"), QObject::tr("multi-control-ws.fleet.sent_plan_real"),
                     QObject::tr("multi-control-ws.fleet.arrived_expected_real")}, rows));
  if (!run.is_object()) return show(run_, {});

  const auto one = [](double value) { return QString::number(value, 'f', 1).toStdString(); };
  double first = 1e9, last = 0.0;
  std::size_t arrived = 0;
  if (run["arrived"].is_object())
    for (const auto& [order, at] : run["arrived"].as_object()) first = std::min(first, at.as_double()), last = std::max(last, at.as_double()), ++arrived;
  if (!run["finished"].as_bool()) show(run_, q(text("multi-control-ws.fleet.running_s_arrived", one(run["elapsed"].as_double()), std::to_string(arrived), std::to_string(rows.size()))));
  else if (arrived == static_cast<std::size_t>(rows.size())) show(run_, q(text("multi-control-ws.fleet.done_last_arrival_s_spread", one(last), one(last - first), run["folder"].as_string())));
  else show(run_, QObject::tr("multi-control-ws.fleet.stopped"));
}

}  // namespace multi_control
