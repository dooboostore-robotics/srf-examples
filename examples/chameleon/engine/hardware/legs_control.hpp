#pragma once
// The legs for srf-control. State: <joint>/position, /velocity, /effort (A, as opencr-srf). Command: <joint>/position (NaN until a controller writes one)
#include <memory>
#include <vector>

#include "engine/hardware/legs.hpp"
#include "srf_engine/device/control.hpp"

namespace chameleon {

class LegsControl final : public srf_engine::device::Control {
 public:
  explicit LegsControl(Legs& legs);

  std::vector<std::shared_ptr<srf_engine::device::StateInterface>> export_state_interfaces() override;
  std::vector<std::shared_ptr<srf_engine::device::CommandInterface>> export_command_interfaces() override { return commands_; }
  bool read(double time, double period) override;  // false: a motor has not told where it is
  bool write(double time, double period) override;

 private:
  Legs& legs_;
  std::vector<std::shared_ptr<srf_engine::device::StateInterface>> states_;  // position, velocity, effort of each motor
  std::vector<std::shared_ptr<srf_engine::device::StateInterface>> fingers_;  // the other finger of each gripper: one motor moves both
  std::vector<std::shared_ptr<srf_engine::device::CommandInterface>> commands_;
};

}  // namespace chameleon
