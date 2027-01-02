#include "engine/devices/control/legs_control.hpp"

#include <cmath>
#include <limits>

namespace chameleon {

LegsControl::LegsControl(Legs& legs) : legs_(legs) {
  for (std::size_t b = 0; b < 2; ++b) {
    for (std::size_t i = 0; i < LegBoard::kMotors; ++i) {
      for (const char* value : {"/position", "/velocity", "/effort"}) states_.push_back(std::make_shared<srf_engine::device::StateInterface>(legs.joint(b, i) + value));
      commands_.push_back(std::make_shared<srf_engine::device::CommandInterface>(legs.joint(b, i) + "/position", std::numeric_limits<double>::quiet_NaN()));
    }
    for (const auto& leg : legs.boards()[b]->legs()) fingers_.push_back(std::make_shared<srf_engine::device::StateInterface>(leg + "_gripper_right_joint/position"));
  }
}

std::vector<std::shared_ptr<srf_engine::device::StateInterface>> LegsControl::export_state_interfaces() {
  auto out = states_;
  out.insert(out.end(), fingers_.begin(), fingers_.end());
  return out;
}

bool LegsControl::read(double, double) {
  bool known = true;
  for (std::size_t b = 0; b < 2; ++b) {
    const auto motors = legs_.boards()[b]->motors();
    for (std::size_t i = 0; i < motors.size(); ++i) {
      if (!std::isfinite(motors[i].position)) {
        known = false;
        continue;
      }
      const std::size_t at = 3 * (b * LegBoard::kMotors + i);
      states_[at]->set(motors[i].position), states_[at + 1]->set(motors[i].velocity), states_[at + 2]->set(motors[i].current);
      if (i % LegBoard::kPerLeg == 4) fingers_[2 * b + i / LegBoard::kPerLeg]->set(motors[i].position);
    }
  }
  return known;
}

bool LegsControl::write(double time, double) {
  Legs::Targets targets{};
  for (std::size_t i = 0; i < commands_.size(); ++i) targets[i / LegBoard::kMotors][i % LegBoard::kMotors] = commands_[i]->get();
  legs_.write(targets, time);
  return true;
}

}  // namespace chameleon
