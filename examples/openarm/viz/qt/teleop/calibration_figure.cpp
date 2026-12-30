#include "viz/qt/teleop/calibration_figure.hpp"

#include <QEasingCurve>
#include <QPainter>
#include <QPainterPath>
#include <QStyle>

#include <algorithm>
#include <cmath>

namespace openarm::qt {
namespace {

constexpr QRectF kPage(0.0, -34.0, 290.0, 184.0);
constexpr QPointF kElbow(30.0, 112.0);
constexpr double kRound = 1.6, kLift = 32.0;  // s, °

}  // namespace

CalibrationFigure::CalibrationFigure(QWidget* parent) : QWidget(parent) { time_.start(); }

void CalibrationFigure::show_step(const std::string& step, double left) {
  if (step != step_) time_.start();
  step_ = step;
  left_ = step == "still" && left > 0.0 ? QString::number(static_cast<int>(std::ceil(left))) : QString();
  update();
}

double CalibrationFigure::lifted() const {
  if (step_ == "still") return 0.0;
  if (style()->styleHint(QStyle::SH_Widget_Animation_Duration, nullptr, this) == 0) return step_ == "raise" ? kLift : 0.0;  // the desktop is set to less motion
  const double part = std::fmod(time_.elapsed() / 1000.0, kRound) / kRound;
  const double up = kLift * QEasingCurve(QEasingCurve::InOutSine).valueForProgress(std::clamp(((step_ == "lower" ? 1.0 - part : part) - 0.15) / 0.6, 0.0, 1.0));
  return up;
}

void CalibrationFigure::resizeEvent(QResizeEvent*) { setFixedHeight(static_cast<int>(width() * kPage.height() / kPage.width())); }

void CalibrationFigure::paintEvent(QPaintEvent*) {
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.scale(width() / kPage.width(), width() / kPage.width());
  painter.translate(-kPage.topLeft());
  auto font = painter.font();
  font.setPixelSize(13);
  font.setWeight(QFont::DemiBold);
  painter.setFont(font);
  const QColor words("#cfd9e6"), orange("#ffb36b"), blue("#35c5ff");
  const auto write = [&](QRectF box, const QString& text, const QColor& color, Qt::Alignment side = Qt::AlignLeft) {
    painter.setPen(color);
    painter.drawText(box, side | Qt::AlignVCenter | Qt::TextDontClip, text);
  };
  const auto fill = [&](const QColor& color, const QPen& pen = Qt::NoPen) { painter.setBrush(color), painter.setPen(pen); };

  if (step_ == "raise") {
    painter.setBrush(Qt::NoBrush);
    painter.setPen(QPen(orange, 2.5, Qt::CustomDashLine));
    auto dashes = painter.pen();
    dashes.setDashPattern({2.0, 1.6});
    painter.setPen(dashes);
    painter.drawArc(QRectF(kElbow - QPointF(238, 238), QSizeF(476, 476)), 0, static_cast<int>(25.8 * 16));
    fill(orange);
    painter.drawPolygon(QPolygonF{{236, 14}, {238, -1}, {250, 7}});
  }
  write({6, 131, 64, 20}, QObject::tr("teleop.guide_elbow"), words);
  write({154, 131, 130, 20}, QObject::tr("teleop.guide_front") + " →", words, Qt::AlignRight);
  painter.setPen(QPen(QColor("#335c8c"), 28, Qt::SolidLine, Qt::RoundCap));  // 위팔
  painter.drawLine(QPointF(30, 108), QPointF(30, -14));
  if (step_ != "raise") {
    painter.setPen(QPen(words, 2));
    painter.setBrush(Qt::NoBrush);
    painter.drawPolyline(QPolygonF{{46, 78}, {62, 78}, {62, 94}});
  }

  painter.translate(kElbow);
  painter.rotate(-lifted());
  painter.translate(-kElbow);
  painter.setPen(QPen(QColor("#3f6ea5"), 28, Qt::SolidLine, Qt::RoundCap));  // 아래팔
  painter.drawLine(kElbow, QPointF(128, 106));
  const QColor skin("#e8b48c");
  QPainterPath hand({126, 92});
  hand.quadTo({150, 86}, {176, 92});
  hand.quadTo({194, 96}, {200, 106});
  hand.lineTo(196, 111);
  hand.lineTo(130, 118);
  hand.closeSubpath();
  fill(skin);
  painter.drawPath(hand);
  fill(QColor("#d5dde8"));
  painter.drawRoundedRect(QRectF(136, 112, 86, 11), 4, 4);
  painter.fillRect(QRectF(141, 110.5, 76, 4), blue);
  fill(skin, QPen(QColor("#a9744f"), 1));
  for (const auto& finger : {QRectF(150, 106, 11, 22), QRectF(163, 106, 11, 22), QRectF(176, 107, 11, 21)}) painter.drawRoundedRect(finger, 5.5, 5.5);
  write({226, 111, 64, 20}, QObject::tr("teleop.guide_phone"), words);
  painter.setPen(QPen(blue, 1.2));
  painter.drawLine(QPointF(210, 110), QPointF(214, 92));
  write({203, 72, 64, 20}, QObject::tr("teleop.guide_screen"), blue);

  if (left_.isEmpty()) return;
  painter.resetTransform();
  font.setPixelSize(40);
  font.setWeight(QFont::Bold);
  painter.setFont(font);
  painter.setPen(orange);
  painter.drawText(rect(), Qt::AlignTop | Qt::AlignRight, left_);
}

}  // namespace openarm::qt
