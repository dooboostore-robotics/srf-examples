#pragma once
// 폰에서 팔까지의 노드 전부. robot 과 simulator 의 App 안에서 돈다: 폰마다 SensorStreamNode (engine/teleop/phones.hpp), 그리고 두 팔을 움직이는 IphoneImuArmTeleopNode. 뒤의 것은 꺼진 채로 시작한다
#include "engine/nodes/iphone_imu_arm_teleop_node.hpp"
#include "engine/teleop/phones.hpp"
#include "openarm_srf/arms/arms_config.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"

namespace openarm {

class PhoneTeleop {
 public:
  // config 의 phones · sensor_stream · teleop. 하나라도 없거나 틀렸으면 std::runtime_error. check 가 이것보다 오래 산다
  PhoneTeleop(srf_engine::Context& context, const srf_engine::AppConfig& config, const openarm_srf::ArmsConfig& arms, const openarm_srf::ArmCheck& check);

 private:
  Phones phones_;
  IphoneImuArmTeleopNode teleop_;
};

}  // namespace openarm
