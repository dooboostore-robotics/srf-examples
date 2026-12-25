#pragma once

// 시뮬레이터 창 오른쪽의 팔 패널: 관절마다 슬라이더 (목표 각 — 팔은 1.5 rad/s 로 따라간다). recycling-ws 의 ArmPanel 자리.
#include <QLabel>
#include <QSlider>
#include <QVBoxLayout>
#include <QWidget>

#include "srf_engine/math.hpp"
#include "srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp"
#include "srf_simulator/scene/sim_ui_plugin.hpp"

class ArmPanel final : public QWidget {
 public:
  explicit ArmPanel(srf_simulator::robots::robotis::TurtleBot3Manipulation& robot) {
    using Joints = srf_simulator::robots::robotis::OpenManipulatorX::Joints;  // 슬라이더 범위 = 이 로봇 URDF 의 관절 한계
    static constexpr double kPi = srf_engine::math::kPi;
    static constexpr Joints kLower{-kPi, -kPi, -kPi, -1.79, -0.010}, kUpper{kPi, kPi, kPi, 2.04, 0.019};
    static const char* const names[5] = {"joint1 (돌리기)", "joint2 (어깨)", "joint3 (팔꿈치)", "joint4 (손목)", "그리퍼"};
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    const auto target = robot.arm_target();
    for (std::size_t i = 0; i < 5; ++i) {
      auto* label = new QLabel;
      auto* slider = new QSlider(Qt::Horizontal);
      slider->setRange(0, 1000);
      slider->setFocusPolicy(Qt::NoFocus);
      slider->setValue(static_cast<int>((target[i] - kLower[i]) / (kUpper[i] - kLower[i]) * 1000));
      const auto show = [=](int value) {
        const double v = kLower[i] + (kUpper[i] - kLower[i]) * value / 1000.0;
        label->setText(i < 4 ? QString("%1  %2°").arg(names[i]).arg(v * 180.0 / kPi, 0, 'f', 0) : QString("%1  %2 mm").arg(names[i]).arg(v * 1000.0, 0, 'f', 0));
        return v;
      };
      show(slider->value());
      QObject::connect(slider, &QSlider::valueChanged, this, [=, &robot](int value) {
        auto next = robot.arm_target();
        next[i] = show(value);
        robot.set_arm_target(next);
      });
      layout->addWidget(label);
      layout->addWidget(slider);
    }
  }
};

// 화면 플러그인: 창 오른쪽에 "<로봇 이름> · 팔" 탭으로 붙인다 (로봇마다 하나)
class ArmPanelPlugin final : public srf_simulator::SimUiPlugin {
 public:
  ArmPanelPlugin(srf_simulator::robots::robotis::TurtleBot3Manipulation& robot, std::string robot_name)
      : srf_simulator::SimUiPlugin({"points_map_surface.arm_panel." + robot_name, robot_name + " arm", "1.0", {}}), robot_(robot), name_(std::move(robot_name)) {}
  void initialize(srf_simulator::SimWindowHost& host) override {  // 그 로봇을 고르면 보인다
    srf_simulator::RobotSlot* slot = host.simulation() != nullptr ? host.simulation()->find_robot(name_) : nullptr;
    host.add_tab(new ArmPanel(robot_), QString::fromStdString(name_ + " · 팔"), false, slot);
  }

 private:
  srf_simulator::robots::robotis::TurtleBot3Manipulation& robot_;
  std::string name_;
};
