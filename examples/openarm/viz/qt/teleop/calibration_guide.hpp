#pragma once
// 노드가 어느 쪽이 앞인지 배우도록 사람이 폰 하나로 하는 것, 한 번에 한 걸음씩 (engine/teleop/phone_calibration.hpp). 할 것이 없으면 안 보인다
#include <QElapsedTimer>
#include <QFrame>

#include <string>

class QLabel;

namespace openarm::qt {

class CalibrationFigure;

class CalibrationGuide final : public QFrame {
 public:
  explicit CalibrationGuide(QWidget* parent = nullptr);
  void show_step(const std::string& step, double left);  // still · raise · lower · done. "-" = 할 것이 없다

 private:
  CalibrationFigure* figure_;
  QLabel* text_;
  std::string step_ = "-";
  QElapsedTimer done_;
};

}  // namespace openarm::qt
