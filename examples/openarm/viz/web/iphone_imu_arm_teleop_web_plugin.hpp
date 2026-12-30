#pragma once
// 웹 탭 "폰으로 팔 움직이기": 두 폰의 움직임, 두 팔의 모양, 제어 시작 · 중지 (front/teleop). 노드 iphone_imu_arm_teleop 이 있는 App 에게
//   teleop/start → {} · {error}: 노드를 켠다 (activate). error 는 켜지지 않은 까닭
//   teleop/stop → {} · {error}: 붙은 App 모두의 그 노드를 끈다. 화면이 고른 App (★) 이 다른 것이어도 팔은 선다
#include "srf_engine/lifecycle/lifecycle_service_client.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"
#include "viz/core/phone_teleop_model.hpp"

namespace openarm {

class IphoneImuArmTeleopWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  IphoneImuArmTeleopWebPlugin(const srf_engine::Json& teleop, srf_engine::LifecycleServiceClient& node);  // configs/teleop.yaml: 폰 → 팔. node 가 이것보다 오래 산다
  void configure(srf_viz::web::VizWebHost& host) override;

 private:
  IphoneImuArmTeleopWebPlugin(PhoneTeleopModel::Phones phones, srf_engine::LifecycleServiceClient& node);
  PhoneTeleopModel::Phones phones_;  // 폰 → 제어기
  srf_engine::LifecycleServiceClient& teleop_;
};

}  // namespace openarm
