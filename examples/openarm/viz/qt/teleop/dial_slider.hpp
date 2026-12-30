#pragma once
// 이름 · 값 · 막대 하나: 사람이 움직이는 중에도 바꾸는 노드의 파라미터
#include <QWidget>

#include <functional>

#include "viz/core/phone_teleop_model.hpp"

class QLabel;
class QSlider;

namespace openarm::qt {

class DialSlider final : public QWidget {
 public:
  using Dial = PhoneTeleopModel::Dial;
  DialSlider(const Dial& dial, std::function<void(double)> set, QWidget* parent = nullptr);  // set: 사람이 놓은 값
  void show_dial(const Dial& dial);

 protected:
  bool eventFilter(QObject* watched, QEvent* event) override;

 private:
  void write(double value);

  const double least_, step_;
  const QString unit_;
  QLabel* value_;
  QSlider* slider_;
};

}  // namespace openarm::qt
