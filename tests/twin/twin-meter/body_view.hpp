#pragma once
// "나" 의 그림: 처음에는 모두 점선과 물음표이고, 알아낸 것만 제 크기로 채워진다. 위 = 옆에서 본 것 (앞이 오른쪽), 아래 = 위에서 본 것 (앞이 위)
#include <QPainter>
#include <QPainterPath>
#include <QWidget>

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <utility>

#include "srf_twin/calibration/meter.hpp"

class BodyView final : public QWidget {
 public:
  explicit BodyView(QWidget* parent) : QWidget(parent) { setFixedHeight(392); }
  void set(std::map<std::string, srf_twin::Measured> values) {
    values_ = std::move(values);
    update();
  }

 protected:
  void paintEvent(QPaintEvent*) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(Qt::NoPen), p.setBrush(QColor("#0b1017")), p.drawRoundedRect(rect(), 10, 10);
    const auto height = at("height"), camera_x = at("camera_x"), camera_y = at("camera_y"), axle_x = at("axle_x"), axle_y = at("axle_y"), separation = at("separation"), left = at("wheel_left"), right = at("wheel_right");
    // 라이다가 원점이다. 모르는 것은 아무 데나 점선으로 (kGuess): 크기에 뜻이 없다
    const double reach = std::max({0.2, 0.9 * separation.value_or(0.0), 1.6 * height.value_or(0.0), 1.3 * at("lidar_z").value_or(0.0), 1.6 * std::abs(camera_x.value_or(0.0)), 1.6 * std::abs(axle_x.value_or(0.0))});
    const double scale = 105.0 / reach;  // px / m
    const double eye_x = camera_x.value_or(0.09), eye_z = height.value_or(0.1), wheel_x = axle_x.value_or(0.03), radius = left.value_or(0.035);

    // 옆에서
    const QPointF floor(width() * 0.3, 158.0);
    title(p, {12, 20}, QStringLiteral("옆에서"));
    p.setPen(QPen(QColor("#3a4658"), 2)), p.drawLine(QPointF(16, floor.y()), QPointF(width() - 16, floor.y()));
    const auto side = [&](double x, double z) { return QPointF(floor.x() + x * scale, floor.y() - z * scale); };
    const QPointF eye = side(eye_x, eye_z);
    wedge(p, eye, -at("pitch").value_or(0.0), at("fov_v"), 0.75);
    circle(p, side(wheel_x, radius), radius * scale, left.has_value());
    if (left) note(p, side(wheel_x, 0.0) + QPointF(-44, 18), QStringLiteral("바퀴 r %1 mm").arg(500.0 * (*left + right.value_or(*left)), 0, 'f', 1));
    else mark(p, side(wheel_x, radius));
    const auto lidar_z = at("lidar_z");
    const QPointF lidar = side(0.0, lidar_z.value_or(1.3 * eye_z));
    p.setPen(QPen(QColor("#ff6b5e"), 2, lidar_z ? Qt::SolidLine : Qt::DashLine)), p.setBrush(QColor("#0b1017")), p.drawRect(QRectF(lidar.x() - 11, lidar.y() - 5, 22, 10));
    if (lidar_z) p.setPen(QPen(QColor("#6b7a90"), 1, Qt::DashLine)), p.drawLine(lidar + QPointF(0, 5), QPointF(lidar.x(), floor.y())), note(p, lidar + QPointF(-66, 4), QStringLiteral("%1 mm").arg(*lidar_z * 1e3, 0, 'f', 0));
    else mark(p, lidar);
    dot(p, eye, height.has_value());
    if (height) {
      p.setPen(QPen(QColor("#6b7a90"), 1, Qt::DashLine)), p.drawLine(eye, QPointF(eye.x(), floor.y()));
      note(p, QPointF(eye.x() + 6, 0.5 * (eye.y() + floor.y()) + 12), QStringLiteral("%1 mm").arg(*height * 1e3, 0, 'f', 0));
    } else mark(p, eye);
    if (const auto fov = at("fov_v")) note(p, eye + QPointF(68, 4), QStringLiteral("%1°").arg(degrees(*fov), 0, 'f', 1));

    // 위에서
    const QPointF middle(width() * 0.5, 328.0);
    p.setPen(QPen(QColor("#1d2633"), 1)), p.drawLine(QPointF(0, 190), QPointF(width(), 190));
    title(p, {12, 210}, QStringLiteral("위에서"));
    const auto top = [&](double x, double y) { return QPointF(middle.x() - y * scale, middle.y() - x * scale); };
    const QPointF eye_top = top(eye_x, camera_y.value_or(0.0));
    wedge(p, eye_top, 0.5 * 3.14159265 + at("camera_yaw").value_or(0.0), at("fov_h"), 0.7, 74.0);
    if (const auto fov = at("fov_h")) note(p, eye_top + QPointF(-16, -36), QStringLiteral("%1°").arg(degrees(*fov), 0, 'f', 1));
    const double half = 0.5 * separation.value_or(0.24), axle_side = axle_y.value_or(0.0);
    line(p, top(wheel_x, axle_side + half), top(wheel_x, axle_side - half), separation.has_value());
    for (const double y : {axle_side + half, axle_side - half}) {
      const QPointF c = top(wheel_x, y);
      pen(p, separation.has_value()), p.drawRoundedRect(QRectF(c.x() - 5, c.y() - radius * scale, 10, 2.0 * radius * scale), 3, 3);
      if (!separation) mark(p, c);
    }
    if (separation) note(p, top(wheel_x, axle_side) + QPointF(8, 17), QStringLiteral("%1 mm").arg(*separation * 1e3, 0, 'f', 0));
    dot(p, eye_top, camera_x.has_value());
    if (!camera_x) mark(p, eye_top);
    p.setPen(QPen(QColor("#ff6b5e"), 2)), p.setBrush(QColor("#0b1017")), p.drawEllipse(top(0.0, 0.0), 7, 7);
    p.setPen(QColor("#ff8d82")), p.drawText(top(0.0, 0.0) + QPointF(-52, 14), QStringLiteral("라이다"));
  }

 private:
  static double degrees(double radians) { return radians * 180.0 / 3.14159265358979; }
  [[nodiscard]] std::optional<double> at(const char* name) const {
    const auto found = values_.find(name);
    return found == values_.end() ? std::nullopt : std::optional<double>(found->second.value);
  }
  static void pen(QPainter& p, bool known) {
    p.setPen(known ? QPen(QColor("#ffc65c"), 2.5) : QPen(QColor("#4a586c"), 1.5, Qt::DashLine));
    p.setBrush(known ? QBrush(QColor(255, 198, 92, 45)) : QBrush(Qt::NoBrush));
  }
  static void circle(QPainter& p, const QPointF& c, double r, bool known) { pen(p, known), p.drawEllipse(c, r, r); }
  static void line(QPainter& p, const QPointF& a, const QPointF& b, bool known) { pen(p, known), p.drawLine(a, b); }
  static void dot(QPainter& p, const QPointF& c, bool known) { pen(p, known), p.drawEllipse(c, 7, 7); }
  static void mark(QPainter& p, const QPointF& c) {
    QFont font = p.font();
    p.save(), font.setPixelSize(15), font.setBold(true), p.setFont(font), p.setPen(QColor("#8b9bb2"));
    p.drawText(QRectF(c.x() - 12, c.y() - 12, 24, 24), Qt::AlignCenter, QStringLiteral("?")), p.restore();
  }
  static void note(QPainter& p, const QPointF& where, const QString& text) {
    QFont font = p.font();
    p.save(), font.setPixelSize(13), font.setBold(true), p.setFont(font), p.setPen(QColor("#ffe2a8")), p.drawText(where, text), p.restore();
  }
  static void title(QPainter& p, const QPointF& where, const QString& text) { p.setPen(QColor("#6b7a90")), p.drawText(where, text); }
  static void wedge(QPainter& p, const QPointF& eye, double direction, std::optional<double> fov, double guess, double length = 105.0) {  // direction: 오른쪽이 0, 위로 +
    const double spread = fov.value_or(guess);
    QPainterPath path(eye);
    for (int i = 0; i <= 24; ++i) {
      const double a = direction + spread * (i / 24.0 - 0.5);
      path.lineTo(eye + QPointF(length * std::cos(a), -length * std::sin(a)));
    }
    path.closeSubpath();
    p.setPen(fov ? QPen(QColor(120, 200, 255, 150), 1.5) : QPen(QColor("#33404f"), 1.2, Qt::DashLine)), p.setBrush(fov ? QBrush(QColor(120, 200, 255, 38)) : QBrush(Qt::NoBrush)), p.drawPath(path);
  }
  std::map<std::string, srf_twin::Measured> values_;
};
