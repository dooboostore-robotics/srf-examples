#pragma once
// 옆에서 본 팔과 폰: 직각으로 든다, 위로 30° 든다, 다시 내린다 (웹의 front/teleop/CalibrationGuide.ts 와 같은 그림)
#include <QElapsedTimer>
#include <QWidget>

#include <string>

namespace openarm::qt {

class CalibrationFigure final : public QWidget {
 public:
  explicit CalibrationFigure(QWidget* parent = nullptr);
  void show_step(const std::string& step, double left);  // still · raise · lower. left: still 이 적어도 몇 초 남았나

 protected:
  void paintEvent(QPaintEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;

 private:
  [[nodiscard]] double lifted() const;  // °

  std::string step_;
  QString left_;
  QElapsedTimer time_;
};

}  // namespace openarm::qt
