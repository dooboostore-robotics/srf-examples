#include "engine/hardware/legs.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace chameleon {

using srf_engine::hardware::EStop;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr std::size_t kAhead = 3;  // cycles: a motor that is fast does not stop at once
constexpr double kStill = 0.2;     // rad/s
constexpr double kAtMost = 0.8 * kBoardAmperes;  // in the simulator a board takes up to a fifth more than this says
}  // namespace

Legs::Legs(LegBoard& left, LegBoard& right, const srf_engine::UrdfRobot& urdf) : boards_{&left, &right} {
  for (std::size_t b = 0; b < 2; ++b) {
    sent_[b].fill(kNaN), out_[b].fill(kNaN);
    for (std::size_t i = 0; i < LegBoard::kMotors; ++i) {
      const auto name = joint(b, i);
      const auto found = std::find_if(urdf.joints.begin(), urdf.joints.end(), [&](const auto& one) { return one.name == name; });
      if (found == urdf.joints.end()) throw std::runtime_error("the URDF has no joint " + name);
      limits_[b][i] = {found->lower, found->upper};
    }
  }
}

std::string Legs::joint(std::size_t board, std::size_t motor) const {
  const std::size_t one = motor % LegBoard::kPerLeg;
  return boards_[board]->legs()[motor / LegBoard::kPerLeg] + (one < 4 ? "_joint" + std::to_string(one + 1) : "_gripper_left_joint");
}

bool Legs::ready() const {
  if (e_stop_level()) return false;
  return std::all_of(boards_.begin(), boards_.end(), [](const LegBoard* board) {
    const auto motors = board->motors();
    return board->is_connected() && std::all_of(motors.begin(), motors.end(), [](const Motor& motor) { return std::isfinite(motor.position); });
  });
}

void Legs::start() { for (auto* board : boards_) board->start(); }
void Legs::stop() { for (auto* board : boards_) board->stop(); }
void Legs::connect() { for (auto* board : boards_) board->connect(); }
void Legs::disconnect() { for (auto* board : boards_) board->disconnect(); }
bool Legs::is_connected() const { return boards_[0]->is_connected() && boards_[1]->is_connected(); }

// What would all motors of the board take in the next cycles? Too much: they get only a part of the way, until it fits
LegBoard::Targets Legs::ease(std::size_t board, double dt, double& share) {
  const auto motors = boards_[board]->motors();
  auto& plans = plans_[board];
  const auto arm = [&](std::size_t i) { return i % LegBoard::kPerLeg < 4 && std::isfinite(sent_[board][i]) && std::isfinite(motors[i].position); };  // the grippers have their own limit, in the firmware
  for (std::size_t i = 0; i < plans.size(); ++i)
    if (!arm(i)) plans[i] = {};
    else if (!std::isfinite(plans[i].place)) plans[i] = {motors[i].position, 0.0};
  // part 1: as told. 0: it stays at the targets it has, so what holds the body goes on holding it. Less, down to -1: back to where the motors are, and they push no more
  const auto at = [&](std::size_t i, double part) {
    const double now = motors[i].position, held = std::isfinite(out_[board][i]) ? out_[board][i] : now;
    return part >= 0.0 ? held + part * (sent_[board][i] - held) : now + (1.0 + part) * (held - now);
  };
  const auto takes = [&](double part) {
    std::array<double, kAhead> sums;
    sums.fill(kIdleAmperes);
    for (std::size_t i = 0; i < plans.size(); ++i) {
      if (!arm(i)) continue;
      if (std::abs(motors[i].velocity) < kStill) {  // it may be blocked: then it pushes by all that is left to the target
        const double push = amperes(std::clamp(kStiffness * (at(i, part) - motors[i].position), -kMostTorque, kMostTorque), 0.0);
        for (double& sum : sums) sum += push;
        continue;
      }
      MotorAhead motor{plans[i], motors[i].position, motors[i].velocity};
      for (double& sum : sums) motor.go(at(i, part), 1.8 * motors[i].current, dt), sum += amperes(motor.push, motor.speed);  // it holds what it holds now
    }
    return *std::max_element(sums.begin(), sums.end());
  };
  double part = 1.0;
  if (takes(1.0) > kAtMost) {
    part = takes(0.0) > kAtMost ? -1.0 : 0.0;
    for (double half = 0.5; half > 0.005; half /= 2.0)
      if (takes(part + half) <= kAtMost) part += half;
  }
  auto out = sent_[board];
  for (std::size_t i = 0; i < plans.size(); ++i)
    if (arm(i)) {
      out[i] = at(i, part);
      for (double t = 0.0; t < dt - 1e-9; t += MotorAhead::kStep) plans[i].go(out[i], MotorAhead::kStep);
    }
  share = std::min(share, part);
  return out_[board] = out;
}

void Legs::write(const Targets& targets, double time) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (e_stop_ == EStop::ReleaseTorque) {  // again and again: a board that was plugged in again has its torque on
    if (time - let_go_at_ < 0.5) return;
    let_go_at_ = time;
    for (auto* board : boards_) board->send_torque(false);
    return;
  }
  const bool together = is_connected();
  double share = 1.0;
  const double dt = std::clamp(time - std::exchange(written_at_, time), 0.0, 0.1);
  for (std::size_t b = 0; b < 2; ++b) {
    if (!boards_[b]->is_connected()) {
      sent_[b].fill(kNaN), out_[b].fill(kNaN);  // it may have been without power: it stays where it is until "stand"
      continue;
    }
    for (std::size_t i = 0; together && !e_stop_ && i < LegBoard::kMotors; ++i)  // two legs do not walk on alone
      if (std::isfinite(targets[b][i])) sent_[b][i] = std::clamp(targets[b][i], limits_[b][i][0], limits_[b][i][1]);
    if (std::any_of(sent_[b].begin(), sent_[b].end(), [](double one) { return std::isfinite(one); })) boards_[b]->send(ease(b, dt, share));
  }
  eased_ = share;
}

void Legs::e_stop(EStop level) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (e_stop_ == level || e_stop_ == EStop::ReleaseTorque) return;  // holding does not give the torque back
  e_stop_ = level;
  if (level == EStop::HoldTorque) return;  // write() goes on telling the last targets
  for (std::size_t b = 0; b < 2; ++b) sent_[b].fill(kNaN), out_[b].fill(kNaN), boards_[b]->send_torque(false);
}

void Legs::e_stop_reset() {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (e_stop_ == EStop::ReleaseTorque) {
    if (!is_connected()) return;  // stays on: a board that does not hear it would leave two legs without torque
    for (auto* board : boards_) board->send_torque(true);
  }
  e_stop_.reset();
}

std::optional<EStop> Legs::e_stop_level() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return e_stop_;
}

}  // namespace chameleon
