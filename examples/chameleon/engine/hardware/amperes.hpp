#pragma once
// What the motors take out of the 12 V of their board, worked out before they are told to move. An OpenCR gives 4.5 A, with more it switches off and the legs are limp
#include <algorithm>
#include <cmath>
#include <limits>

namespace chameleon {

constexpr double kBoardAmperes = 4.5;    // A, the most an OpenCR gives to its motors
constexpr double kIdleAmperes = 0.4;     // A, the board and ten motors that do nothing
constexpr double kMostTorque = 4.1;      // N m, of an XM430-W350
constexpr double kStiffness = 19.0;      // N m/rad, of a motor that holds: the XM430-W350 with ARM_POSITION_P_GAIN of firmware/
constexpr double kLegInertia = 0.01;     // kg m2, of its rotor and what it turns. With it the forecast fits what the simulator measures: 3.0 A for 2.5 A
constexpr double kDamping = 1.0;         // N m s/rad: the faster it turns the less it pushes

// A, of the 12 V, for one motor that pushes with that torque (N m) and turns that fast (rad/s). XM430-W350: 1.8 N m/A, 5.2 ohm, 1.8 V for 1 rad/s. One that is pushed back gives nothing back
inline double amperes(double torque, double speed) {
  const double current = torque / 1.8;
  return std::max(0.0, current * (5.2 * current + 1.8 * speed) / 12.0);
}

// Where a motor is by its own plan: it does not jump to a target, it goes there as ARM_PROFILE_VELOCITY and ARM_PROFILE_ACCELERATION of firmware/ allow. It pushes by how far it is from this plan, not from the target
struct Plan {
  static constexpr double kFastest = 4.8, kFaster = 74.9;  // rad/s, rad/s2
  double place = std::numeric_limits<double>::quiet_NaN(), speed = 0.0;  // rad, rad/s

  void go(double target, double dt) {
    const double off = target - place, want = std::clamp(std::copysign(std::sqrt(2.0 * kFaster * std::abs(off)), off), -kFastest, kFastest);
    speed += std::clamp(want - speed, -kFaster * dt, kFaster * dt);
    if (speed * off >= 0.0 && std::abs(off) <= std::abs(speed) * dt) place = target, speed = 0.0;
    else place += speed * dt;
  }
};

// A motor as the spring it is: it goes after its plan, and pushes by how far it is from that
struct MotorAhead {
  static constexpr double kStep = 0.002;  // s
  Plan plan;
  double place = 0.0, speed = 0.0, push = 0.0;  // rad, rad/s, N m

  // load: N m, what it has to hold
  void go(double target, double load, double time) {
    for (double t = 0.0; t < time - 1e-9; t += kStep) {
      plan.go(target, kStep);
      push = std::clamp(kStiffness * (plan.place - place) - kDamping * speed, -kMostTorque, kMostTorque);
      speed += (push - load) / kLegInertia * kStep, place += speed * kStep;
    }
  }
};

}  // namespace chameleon
