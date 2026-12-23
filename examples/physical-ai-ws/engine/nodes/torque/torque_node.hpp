#pragma once
// 모터 토크를 켜고 끄는 서비스와 그 상태. 토크를 끄면 사람이 손으로 팔을 움직이고 로봇을 밀 수 있다 (리더).
//   arm/set_torque · wheel/set_torque (std_srvs/SetBool)
//   arm/torque_state · wheel/torque_state (String "on" · "off" · "unknown") — 20 Hz 로 계속 낸다. 받는 쪽 (leader_follower) 의 심장 박동을 겸한다:
//     joint_states 는 OpenCR 이 빠져도 옛 값으로 계속 나가지만, 이것은 보드 상태가 늙으면 unknown 이 된다
#include <map>
#include <optional>
#include <string>

#include "opencr_srf/opencr_device.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"

namespace physical_ai {

inline constexpr const char* ARM_TORQUE_STATE_TOPIC_NAME = "arm/torque_state";
inline constexpr const char* WHEEL_TORQUE_STATE_TOPIC_NAME = "wheel/torque_state";
// 늦게 온 "off" 로 달리지 않게 0.2 s 가 지난 것은 버린다
inline constexpr srf_engine::QoS QOS_TORQUE_STATE = [] { srf_engine::QoS qos = srf_engine::QOS_COMMAND; qos.lifespan = 0.2; return qos; }();

class TorqueNode final : public srf_engine::Node {
 public:
  TorqueNode(srf_engine::Context& context, opencr_srf::OpenCrDevice& device, std::string name = "torque", std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~TorqueNode() override;

 private:
  srf_engine::msgs::SetBoolResponse reply(bool wanted, std::optional<bool> now_is, const char* what);
  void publish_state();

  opencr_srf::OpenCrDevice& device_;
  srf_engine::Parameter<double> data_timeout_;  // 보드 상태 (S 줄, 20 Hz) 가 이보다 늙으면 unknown
};

}  // namespace physical_ai
