#include "viz/qt/teleop/phone_motion_view.hpp"

#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QVBoxLayout>

#include <cmath>
#include <numbers>

#include "qt/look.hpp"
#include "srf_engine/math.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/attitude_view.hpp"
#include "srf_viz/qt/translator.hpp"
#include "viz/qt/teleop/calibration_guide.hpp"

namespace openarm::qt {

using openarm_srf::viz::color_of;
using openarm_srf::viz::look;

PhoneMotionView::PhoneMotionView(QWidget* parent)
    : QWidget(parent), name_(new QLabel(this)), link_(new QLabel(this)), guide_(new CalibrationGuide(this)), attitude_(new srf_viz::qt::AttitudeView({0.5, 1.0, 0.07}, this)), turned_(new QLabel("-", this)) {
  using srf_viz::qt::say;
  auto* lines = new QVBoxLayout(this);
  lines->setContentsMargins(16, 14, 16, 14);
  lines->setSpacing(10);
  auto* title = new QHBoxLayout();
  name_->setStyleSheet("font-size: 15px; font-weight: 700;");
  title->addWidget(name_, 1);
  title->addWidget(link_);
  lines->addLayout(title);
  lines->addWidget(guide_);
  attitude_->setFixedHeight(260);
  lines->addWidget(attitude_);

  auto* table = new QGridLayout();
  table->setHorizontalSpacing(10);
  table->setVerticalSpacing(5);
  table->setColumnStretch(0, 1);
  int line = 0;
  const auto rule = [&] {
    auto* one = new QFrame(this);
    one->setFixedHeight(1);
    one->setStyleSheet("background: #1d2733;");
    table->addWidget(one, line++, 0, 1, 4);
  };
  for (int i = 0; i < 3; ++i) {
    auto* axis = new QLabel(QString("xyz").mid(i, 1), this);
    axis->setStyleSheet("color: #8fa3bd;");
    table->addWidget(axis, line, i + 1, Qt::AlignRight);
    table->setColumnMinimumWidth(i + 1, 44);
  }
  ++line;
  rule();
  const char* names[] = {"teleop.orientation", "teleop.angular", "teleop.linear"};
  for (std::size_t row = 0; row < cells_.size(); ++row) {
    auto* what = say(new QLabel(this), names[row]);
    what->setStyleSheet("color: #8fa3bd;");
    table->addWidget(what, line, 0);
    for (std::size_t i = 0; i < 3; ++i) table->addWidget(cells_[row][i] = new QLabel("-", this), line, static_cast<int>(i) + 1, Qt::AlignRight);
    ++line;
    rule();
  }
  lines->addLayout(table);
  auto* last = new QHBoxLayout();
  last->addWidget(say(new QLabel(this), "teleop.turned"));
  turned_->setStyleSheet("font-weight: 700;");
  last->addWidget(turned_);
  last->addStretch(1);
  lines->addLayout(last);
  lines->addStretch(1);
}

void PhoneMotionView::show_phone(const PhoneTeleopModel::Phone& phone) {
  name_->setText(QString::fromStdString(phone.name + " → " + srf_viz::tr(("openarm-srf.arms." + phone.side).c_str())));
  link_->setText(QString::fromStdString(phone.imu ? srf_viz::i18n::text("teleop.phone_on", std::to_string(std::lround(phone.hz))) : srf_viz::tr("teleop.phone_off")));
  look(link_, color_of(phone.imu ? srf_viz::core::Tone::Good : srf_viz::core::Tone::Error));
  guide_->show_step(phone.step, phone.step_left);
  attitude_->set(phone.imu ? std::optional(phone.imu->orientation) : std::nullopt);
  turned_->setText(QString::fromStdString(phone.turned + (phone.turned == "-" ? "" : "°")));
  if (!phone.imu) {
    for (const auto& row : cells_) for (auto* cell : row) cell->setText("-");
    return;
  }
  const auto write = [&](std::size_t row, std::array<double, 3> values, int digits) { for (std::size_t i = 0; i < 3; ++i) cells_[row][i]->setText(QString::number(values[i], 'f', digits)); };
  const auto turn = srf_engine::math::to_rpy(phone.imu->orientation);
  constexpr double kDegrees = 180.0 / std::numbers::pi;
  write(0, {turn.roll * kDegrees, turn.pitch * kDegrees, turn.yaw * kDegrees}, 1);
  write(1, {phone.imu->angular_velocity.x, phone.imu->angular_velocity.y, phone.imu->angular_velocity.z}, 2);
  write(2, {phone.imu->linear_acceleration.x, phone.imu->linear_acceleration.y, phone.imu->linear_acceleration.z}, 1);
}

}  // namespace openarm::qt
