#pragma once
// Qt 화면의 탭 "폰으로 팔 움직이기" (TeleopView). 웹의 IphoneImuArmTeleopWebPlugin 과 같다
#include <memory>
#include <utility>

#include "core/arms_model.hpp"
#include "srf_viz/qt/viz_plugin.hpp"
#include "viz/core/phone_teleop_model.hpp"

class QTimer;

namespace openarm::qt {

class TeleopView;

class IphoneImuArmTeleopQtPlugin final : public srf_viz::qt::VizPlugin {
 public:
  // 모두 이것보다 오래 산다. mover: OpenArm 칸의 것, 그것이 보낸 길도 이 탭에 보인다. node: 팔 멈추기가 끄는 것과 같은 하나
  IphoneImuArmTeleopQtPlugin(PhoneTeleopModel::Phones phones, srf_engine::LifecycleServiceClient& node, openarm_srf::viz::ArmMover& mover, const openarm_srf::ArmsConfig& arms)
      : VizPlugin({PhoneTeleopModel::kNode, "iPhone → OpenArm", "1.0", {"joint_states", "robot_description"}}), phones_(std::move(phones)), node_(node), mover_(mover), arms_(arms) {}
  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 private:
  const PhoneTeleopModel::Phones phones_;
  srf_engine::LifecycleServiceClient& node_;
  openarm_srf::viz::ArmMover& mover_;
  const openarm_srf::ArmsConfig& arms_;
  std::unique_ptr<PhoneTeleopModel> model_;
  TeleopView* view_ = nullptr;
  QTimer* timer_ = nullptr;
};

}  // namespace openarm::qt
