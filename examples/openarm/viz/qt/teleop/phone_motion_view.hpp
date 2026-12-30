#pragma once
// 폰 하나 (웹의 front/teleop/PhoneMotion.ts): 어떻게 쥐었나, IMU 가 말하는 것, 팔이 따라가기 시작한 뒤로 돌린 각도, 지금 할 것
#include <QWidget>

#include <array>

#include "viz/core/phone_teleop_model.hpp"

class QLabel;

namespace srf_viz::qt {
class AttitudeView;
}

namespace openarm::qt {

class CalibrationGuide;

class PhoneMotionView final : public QWidget {
 public:
  explicit PhoneMotionView(QWidget* parent = nullptr);
  void show_phone(const PhoneTeleopModel::Phone& phone);

 private:
  QLabel* name_;
  QLabel* link_;
  CalibrationGuide* guide_;
  srf_viz::qt::AttitudeView* attitude_;
  std::array<std::array<QLabel*, 3>, 3> cells_{};  // 방향 · 도는 빠르기 · 가속도 의 x · y · z
  QLabel* turned_;
};

}  // namespace openarm::qt
