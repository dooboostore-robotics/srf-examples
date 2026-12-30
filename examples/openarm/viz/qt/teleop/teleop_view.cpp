#include "viz/qt/teleop/teleop_view.hpp"

#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QTimer>
#include <QVBoxLayout>

#include "qt/look.hpp"
#include "srf_viz/qt/translator.hpp"
#include "viz/qt/teleop/dial_slider.hpp"
#include "viz/qt/teleop/phone_motion_view.hpp"

namespace openarm::qt {

using openarm_srf::viz::color_of;
using openarm_srf::viz::look;

TeleopView::TeleopView(srf_viz::qt::VizModel& viz, PhoneTeleopModel& model, openarm_srf::viz::ArmMover& mover, const openarm_srf::ArmsConfig& arms, QWidget* parent)
    : QWidget(parent), model_(model), state_(new QLabel(this)), problem_(new QLabel(this)), start_(new QPushButton(this)), arms_(viz, model, mover, arms, this) {
  using srf_viz::qt::say;
  auto* all = new QVBoxLayout(this);
  all->setContentsMargins(0, 0, 0, 0);
  all->setSpacing(0);
  auto* bar = new QWidget(this);
  auto* line = new QHBoxLayout(bar);
  line->setContentsMargins(16, 12, 16, 12);
  line->setSpacing(12);
  auto* words = new QVBoxLayout();
  words->setSpacing(4);
  for (auto* label : {state_, problem_}) label->setWordWrap(true), words->addWidget(label);
  look(problem_, "color: #ffb36b;");
  line->addLayout(words, 1);
  for (std::size_t i = 0; i < model.dials().size(); ++i) {
    dials_.push_back(new DialSlider(model.dials()[i], [this, i](double value) { model_.set(i, value); }, bar));
    line->addWidget(dials_.back(), 0, Qt::AlignVCenter);
  }
  say(start_, "teleop.start")->setObjectName("teleopStart");
  auto* stop = say(new QPushButton(bar), "teleop.stop");
  stop->setObjectName("teleopStop");
  stop->setStyleSheet("background: #7a2a2a; border-color: #9c3a3a; padding: 10px 20px; font-weight: 600;");
  line->addWidget(start_);
  line->addWidget(stop);
  connect(start_, &QPushButton::clicked, this, [this] { model_.start(); });
  connect(stop, &QPushButton::clicked, this, [this] { model_.stop(); });
  all->addWidget(bar);
  auto* rule = new QWidget(this);
  rule->setFixedHeight(1);
  rule->setStyleSheet("background: #1d2733;");
  all->addWidget(rule);

  auto* columns = new QHBoxLayout();
  columns->setSpacing(1);
  arms_.widget()->setMinimumWidth(120);
  for (std::size_t i = 0; i < model.phones().size(); ++i) {
    auto* side = new QScrollArea(this);
    side->setWidgetResizable(true);
    side->setFrameShape(QFrame::NoFrame);
    side->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    side->setMinimumWidth(300);
    side->setMaximumWidth(330);
    phones_.push_back(new PhoneMotionView(side));
    side->setWidget(phones_.back());
    columns->addWidget(side, 1000);  // 폰의 칸이 먼저 다 넓어지고 남은 것이 팔의 자리다
    if (i == 0) columns->addWidget(arms_.widget(), 1);
  }
  all->addLayout(columns, 1);
  auto* timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, [this] { if (isVisible()) refresh(); });
  timer->start(33);
  refresh();
}

void TeleopView::refresh() {
  model_.tick();
  const auto state = model_.state();
  state_->setText(QString::fromStdString(state.text));
  look(state_, QString("font-size: 16px; font-weight: 700; ") + color_of(state.tone));
  const auto problem = model_.problem();
  problem_->setText(QString::fromStdString(problem));
  problem_->setVisible(!problem.empty());
  start_->setEnabled(model_.can_start());
  look(start_, QString("padding: 10px 20px; font-weight: 600;") + (model_.can_start() ? " background: #1f6f4a; border-color: #54d18c;" : ""));
  for (std::size_t i = 0; i < dials_.size(); ++i) dials_[i]->show_dial(model_.dials()[i]);
  for (std::size_t i = 0; i < phones_.size(); ++i) phones_[i]->show_phone(model_.phones()[i]);
  arms_.refresh();
}

}  // namespace openarm::qt
