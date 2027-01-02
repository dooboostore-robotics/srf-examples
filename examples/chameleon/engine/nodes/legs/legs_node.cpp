#include "engine/nodes/legs/legs_node.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "srf_engine/device/device_manager.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/strings.hpp"

namespace chameleon {

LegsNode::LegsNode(srf_engine::Context& context, Legs& legs) : Node(context, "legs"), legs_(legs), control_(legs) {
  legs_.start();
  if (!context.devices().add(control_, "legs/control", 0.02, 0.02)) throw std::runtime_error("legs/control could not be registered");
  create_timer(0.02, [this] {
    if (auto imu = legs_.boards()[0]->consume_imu()) {
      imu->header.stamp = now(), imu->header.frame_id = "imu_link";
      publish("imu", std::move(*imu), srf_engine::QOS_SENSOR_DATA);
    }
  });
  using opencr_srf::BuzzerRequest, opencr_srf::BuzzerResponse;
  opencr_srf::register_buzzer_codecs();
  for (std::size_t b = 0; b < 2; ++b)
    buzzers_[b] = create_service<BuzzerRequest, BuzzerResponse>(legs_.boards()[b]->name() + "/buzzer", [this, b](const BuzzerRequest& request) {
      if (!legs_.boards()[b]->is_connected()) return BuzzerResponse{false, "not connected"};
      legs_.boards()[b]->beep(request.frequency, request.duration);
      return BuzzerResponse{true, ""};
    });
  create_timer(1.0, [this] { publish_diagnostics(); });
}

LegsNode::~LegsNode() {
  shutdown();
  context().devices().remove("legs/control");
  legs_.stop();
}

void LegsNode::publish_diagnostics() {
  using srf_engine::strings::fixed;
  srf_engine::msgs::DiagnosticArray array;
  array.header.stamp = now();
  const auto stop = legs_.e_stop_level();
  for (std::size_t b = 0; b < 2; ++b) {
    const auto& board = *legs_.boards()[b];
    const auto motors = board.motors();
    srf_engine::msgs::DiagnosticStatus status;
    status.name = "OpenCR " + board.name();
    const auto add = [&status](const std::string& key, const std::string& value) { status.values.push_back({key, value}); };
    const auto worse = [&status](std::uint8_t level, const std::string& message) {
      if (level > status.level) status.level = level, status.message = message;
    };
    status.level = 0, status.message = stop ? "E-STOP" : "ok";
    if (!board.is_connected()) worse(2, "not connected");
    add("connected", board.is_connected() ? "true" : "false");
    add("battery", std::isfinite(board.battery()) ? fixed(board.battery()) : "unknown");
    double amperes = 0.0;
    for (std::size_t i = 0; i < motors.size(); ++i) {
      const auto name = legs_.joint(b, i);
      const auto& motor = motors[i];
      amperes += std::abs(motor.current);
      add(name + "/temperature", std::isfinite(motor.temperature) ? fixed(motor.temperature) : "unknown");
      add(name + "/current", std::isfinite(motor.position) ? fixed(motor.current) : "unknown");
      add(name + "/error", std::to_string(motor.error));
      if (!std::isfinite(motor.position)) worse(2, name + " does not answer");
      if (motor.error != 0) worse(2, name + ": hardware error " + std::to_string(motor.error));
      if (motor.temperature >= 65.0) worse(1, name + " is hot");  // the XM430 stops itself at 80 °C
    }
    add("motor_current", fixed(amperes));
    array.status.push_back(std::move(status));
  }
  publish("diagnostics", std::move(array));
}

}  // namespace chameleon
