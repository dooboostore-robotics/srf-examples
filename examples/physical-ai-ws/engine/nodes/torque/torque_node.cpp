#include "nodes/torque/torque_node.hpp"

#include <utility>

namespace physical_ai {

using srf_engine::msgs::SetBoolRequest;
using srf_engine::msgs::SetBoolResponse;

TorqueNode::TorqueNode(srf_engine::Context& context, opencr_srf::OpenCrDevice& device, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      device_(device),
      data_timeout_(declare_parameter<double>("data_timeout", 0.15, [](double value) { return value > 0.0; })) {
  create_service<SetBoolRequest, SetBoolResponse>("arm/set_torque", [this](const SetBoolRequest& request) {
    device_.set_arm_torque(request.data);
    return reply(request.data, device_.arm_torque(), "팔");
  });
  create_service<SetBoolRequest, SetBoolResponse>("wheel/set_torque", [this](const SetBoolRequest& request) {
    device_.set_wheel_torque(request.data);
    return reply(request.data, device_.wheel_torque(), "바퀴");
  });
  create_timer(0.05, [this] { publish_state(); });
}

TorqueNode::~TorqueNode() { shutdown(); }

SetBoolResponse TorqueNode::reply(bool wanted, std::optional<bool> now_is, const char* what) {
  if (now_is != wanted) return {false, std::string(what) + " 토크를 바꾸지 못했다 (OpenCR 연결 · 모터를 본다)"};
  logger().info("%s 토크를 %s", what, wanted ? "켰다" : "껐다");
  return {true, std::string(what) + (wanted ? " 토크 켜짐" : " 토크 꺼짐")};
}

void TorqueNode::publish_state() {
  const bool fresh = device_.is_connected() && device_.status_age() <= data_timeout_.value();
  const auto text = [fresh](std::optional<bool> on) { return srf_engine::msgs::String{!fresh || !on ? "unknown" : *on ? "on" : "off"}; };
  publish(ARM_TORQUE_STATE_TOPIC_NAME, text(device_.arm_torque()), QOS_TORQUE_STATE);
  publish(WHEEL_TORQUE_STATE_TOPIC_NAME, text(device_.wheel_torque()), QOS_TORQUE_STATE);
}

}  // namespace physical_ai
