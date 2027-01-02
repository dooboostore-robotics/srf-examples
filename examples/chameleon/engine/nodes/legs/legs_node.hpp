#pragma once
// The one thing to create for the legs: registers them with context.devices(), publishes the IMU of the front board ("imu") and what the boards tell ("diagnostics": one status per board), and has the two buzzers (services "front/buzzer" and "rear/buzzer")
#include "engine/hardware/legs_control.hpp"
#include "opencr_srf/buzzer.hpp"
#include "srf_engine/node.hpp"

namespace chameleon {

class LegsNode final : public srf_engine::Node {
 public:
  LegsNode(srf_engine::Context& context, Legs& legs);
  ~LegsNode() override;
  [[nodiscard]] LegsControl& control() { return control_; }

 private:
  void publish_diagnostics();
  Legs& legs_;
  LegsControl control_;
  std::array<srf_engine::ServiceServer, 2> buzzers_;
};

}  // namespace chameleon
