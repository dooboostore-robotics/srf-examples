#pragma once
// 탭 "폰으로 팔 움직이기" (웹의 front/teleop/Teleop.ts): 팔이 폰을 따라가나, 켜고 끄기, 민감도 · 최고 빠르기, 나란히 왼폰 · 두 팔 · 오른폰
#include <QWidget>

#include <vector>

#include "viz/core/phone_teleop_model.hpp"
#include "viz/qt/teleop/teleop_arms.hpp"

class QLabel;
class QPushButton;

namespace openarm::qt {

class DialSlider;
class PhoneMotionView;

class TeleopView final : public QWidget {
 public:
  TeleopView(srf_viz::qt::VizModel& viz, PhoneTeleopModel& model, openarm_srf::viz::ArmMover& mover, const openarm_srf::ArmsConfig& arms, QWidget* parent = nullptr);  // 모두 이것보다 오래 산다
  void refresh();  // 화면이 보이는 동안 1 초에 30 번

 private:
  PhoneTeleopModel& model_;
  QLabel* state_;
  QLabel* problem_;
  QPushButton* start_;
  std::vector<DialSlider*> dials_;
  std::vector<PhoneMotionView*> phones_;
  TeleopArms arms_;
};

}  // namespace openarm::qt
