#include "viz/qt/teleop/calibration_guide.hpp"

#include <QLabel>
#include <QVBoxLayout>

#include <algorithm>
#include <array>

#include "qt/look.hpp"
#include "viz/qt/teleop/calibration_figure.hpp"

namespace openarm::qt {

using openarm_srf::viz::look;
namespace {

constexpr std::array<const char*, 3> kSteps{"still", "raise", "lower"};
constexpr int kDoneMs = 4000;

}  // namespace

CalibrationGuide::CalibrationGuide(QWidget* parent) : QFrame(parent), figure_(new CalibrationFigure(this)), text_(new QLabel(this)) {
  setObjectName("calibrationGuide");
  auto* lines = new QVBoxLayout(this);
  lines->setContentsMargins(12, 10, 12, 10);
  lines->setSpacing(8);
  lines->addWidget(figure_);
  lines->addWidget(text_);
  text_->setWordWrap(true);
  text_->setTextFormat(Qt::RichText);
  hide();
}

void CalibrationGuide::show_step(const std::string& step, double left) {
  const bool finished = step == "done";
  if (finished && step_ != "done" && step_ != "-") done_.start();
  if (!finished) done_.invalidate();
  step_ = step;
  const auto at = std::ranges::find(kSteps, step);
  const bool doing = at != kSteps.end();
  setVisible(doing || (finished && done_.isValid() && done_.elapsed() < kDoneMs));
  if (isHidden()) return;
  const QString color = finished ? "#54d18c" : "#ffb36b";
  look(this, QString("QFrame#calibrationGuide { border: 1px solid %1; border-radius: 8px; } QLabel { color: %1; font-size: 19px; font-weight: 700; }").arg(color));
  figure_->setVisible(doing);
  if (doing) figure_->show_step(step, left);
  const auto words = QObject::tr(("teleop.step_" + step).c_str()).toHtmlEscaped();
  text_->setText(doing ? QString("<span style='color: #8fa3bd; font-size: 14px;'>%1/%2</span> %3").arg(at - kSteps.begin() + 1).arg(kSteps.size()).arg(words) : words);
}

}  // namespace openarm::qt
