#include "viz/qt/teleop/dial_slider.hpp"

#include <QEvent>
#include <QGridLayout>
#include <QLabel>
#include <QSignalBlocker>
#include <QSlider>

#include <cmath>
#include <utility>

#include "srf_viz/qt/translator.hpp"

namespace openarm::qt {

DialSlider::DialSlider(const Dial& dial, std::function<void(double)> set, QWidget* parent)
    : QWidget(parent), least_(dial.least), step_(dial.step), unit_(QString::fromUtf8(dial.unit)), value_(new QLabel("-", this)), slider_(new QSlider(Qt::Horizontal, this)) {
  setFixedWidth(170);
  auto* grid = new QGridLayout(this);
  grid->setContentsMargins(0, 0, 0, 0);
  grid->setSpacing(2);
  grid->addWidget(srf_viz::qt::say(new QLabel(this), ("teleop." + dial.name).c_str()), 0, 0);
  grid->addWidget(value_, 0, 1, Qt::AlignRight);
  grid->addWidget(slider_, 1, 0, 1, 2);
  slider_->setObjectName(QString::fromStdString("teleop_" + dial.name));
  slider_->installEventFilter(this);
  const auto at = [this](int tick) { return least_ + tick * step_; };
  connect(slider_, &QSlider::valueChanged, this, [this, at, set](int tick) {
    write(at(tick));
    if (!slider_->isSliderDown()) set(at(tick));  // 글쇠로 바꿨다
  });
  connect(slider_, &QSlider::sliderReleased, this, [this, at, set] { set(at(slider_->value())); });
  show_dial(dial);
}

// 지나가던 바퀴가 팔의 빠르기를 바꾸면 안 된다
bool DialSlider::eventFilter(QObject* watched, QEvent* event) {
  if (event->type() != QEvent::Wheel) return QWidget::eventFilter(watched, event);
  event->ignore();
  return true;
}

void DialSlider::write(double value) { value_->setText(QString::number(value, 'f', 2) + unit_); }

void DialSlider::show_dial(const Dial& dial) {
  if (dial.sending > 0 || (slider_->isSliderDown() && dial.value)) return;
  const QSignalBlocker quiet(slider_);
  slider_->setEnabled(dial.value.has_value());
  slider_->setRange(0, static_cast<int>(std::floor((dial.most - least_) / step_ + 1e-6)));
  if (!dial.value) return value_->setText("-");
  slider_->setValue(static_cast<int>(std::lround((*dial.value - least_) / step_)));
  write(*dial.value);
}

}  // namespace openarm::qt
