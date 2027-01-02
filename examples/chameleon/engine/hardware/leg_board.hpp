#pragma once
// One OpenCR with two OpenMANIPULATOR-X on its motor bus. The real one (opencr_leg_board.hpp) and the simulated one (simulator/hardware/simulated_leg_board.hpp) are both this.
// The chameleon has two: left (FL, RL) and right (FR, RR), each with its own USB cable
#include <array>
#include <limits>
#include <optional>
#include <string>
#include <utility>

#include "srf_engine/hardware/hardware.hpp"
#include "srf_engine/msgs.hpp"

namespace chameleon {

struct Motor {
  double position = std::numeric_limits<double>::quiet_NaN();  // rad, the gripper m (one finger). NaN: has not told it
  double velocity = 0.0;                                       // rad/s, m/s
  double current = 0.0;                                        // A
  double temperature = std::numeric_limits<double>::quiet_NaN();  // °C. NaN: not known
  int error = 0;                                               // hardware error bits of the DYNAMIXEL, -1 no answer
};

class LegBoard : public srf_engine::hardware::Hardware {
 public:
  static constexpr std::size_t kPerLeg = 5, kMotors = 2 * kPerLeg;  // joint1 … joint4 and the gripper of the first arm, then of the second
  using Motors = std::array<Motor, kMotors>;
  using Targets = std::array<double, kMotors>;  // NaN: nothing new for that motor

  LegBoard(std::string name, std::array<std::string, 2> legs) : name_(std::move(name)), legs_(std::move(legs)) {}
  [[nodiscard]] const std::string& name() const { return name_; }
  [[nodiscard]] const std::array<std::string, 2>& legs() const { return legs_; }

  [[nodiscard]] virtual Motors motors() const = 0;  // all NaN while the board is not connected
  virtual void send(const Targets& targets) = 0;
  virtual void send_torque(bool enabled) = 0;       // on: each motor holds the place where it is
  virtual void beep(int hertz, int milliseconds) = 0;  // does not wait. The next one cuts it off
  [[nodiscard]] virtual std::optional<srf_engine::msgs::Imu> consume_imu() = 0;
  [[nodiscard]] virtual double battery() const = 0;  // V. NaN: not known

 private:
  const std::string name_;
  const std::array<std::string, 2> legs_;
};

}  // namespace chameleon
