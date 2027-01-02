#pragma once
// The one thing to create for the legs: registers them with context.devices(), publishes the IMU of each board ("left/imu", "right/imu") and what the boards tell ("diagnostics": one status per board), and has the two buzzers (services "front/buzzer" and "rear/buzzer")
#include "engine/devices/control/legs_control.hpp"
#include "engine/devices/sensor/leg_board_imu_sensor.hpp"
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
  std::array<double, 2> most_{};  // A, each board gave to its motors since the last diagnostics. Worked out from the motors: an OpenCR does not measure it
  Legs& legs_;
  LegsControl control_;
  std::array<LegBoardImuSensor, 2> imus_;
  std::array<srf_engine::ServiceServer, 2> buzzers_;
};

}  // namespace chameleon
