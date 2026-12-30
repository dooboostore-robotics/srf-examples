#pragma once
// 폰을 따라가는 두 팔, 뒤에서 본 것 (왼쪽이 왼팔): 점 = 폰이 손을 두려는 곳, 비치는 팔 = 관절이 갈 자리, 선 = 손이 가는 길. 빨강 = 더 못 간다. 보기만 한다
#include "qt/arm_view/arm_scene.hpp"
#include "viz/core/phone_teleop_model.hpp"

class QPainter;

namespace openarm::qt {

class TeleopArms {
 public:
  TeleopArms(srf_viz::qt::VizModel& viz, const PhoneTeleopModel& model, openarm_srf::viz::ArmMover& mover, const openarm_srf::ArmsConfig& arms, QWidget* parent);  // 모두 이것보다 오래 산다
  [[nodiscard]] QWidget* widget() const { return arms_.view(); }
  void refresh();

 private:
  void draw(QPainter& painter);
  void draw_goal(QPainter& painter, const srf_viz::qt::TipHandle::Eye& eye, const PhoneTeleopModel::Phone& phone, const srf_engine::msgs::Vector3& hand) const;
  [[nodiscard]] std::vector<srf_engine::msgs::Vector3> way(const PhoneTeleopModel::Phone& phone, const openarm_srf::viz::ArmHandle& arm) const;  // 비면 다 왔거나 안 간다

  const PhoneTeleopModel& model_;
  openarm_srf::viz::ArmScene arms_;
};

}  // namespace openarm::qt
