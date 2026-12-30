#pragma once

#include <QWidget>

#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/scene/sim_ui_plugin.hpp"

#include <array>

class QCheckBox;
class QLabel;
class QSlider;
class QTimer;

namespace manipulator::sim {

// 시뮬레이터 진실 뷰 옆에 붙는 OpenMANIPULATOR 수동 조작 패널.
class ArmPanel final : public QWidget {
 public:
  explicit ArmPanel(srf_simulator::robots::ArmRobot& arm, QWidget* parent = nullptr);

 private:
  void apply_sliders();
  void refresh();
  void set_target(const std::array<double, 5>& target);

  srf_simulator::robots::ArmRobot& arm_;
  std::array<QSlider*, 5> sliders_{};
  std::array<QLabel*, 5> values_{};
  QCheckBox* manual_ = nullptr;
  QTimer* timer_ = nullptr;
  bool updating_ = false;
};

// 화면 플러그인: 시뮬레이터 창 오른쪽에 "Manipulator" 탭으로 팔 조종 (관절 슬라이더 · 수동 · HOME · LOOK) 을 붙인다
class ArmPanelPlugin final : public srf_simulator::SimUiPlugin {
 public:
  explicit ArmPanelPlugin(srf_simulator::robots::ArmRobot& arm) : srf_simulator::SimUiPlugin({"manipulator.arm_panel", "Manipulator", "1.0", {}}), arm_(arm) {}
  void initialize(srf_simulator::SimWindowHost& host) override;

 private:
  srf_simulator::robots::ArmRobot& arm_;
};

}  // namespace manipulator::sim
