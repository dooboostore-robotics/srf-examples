#include "engine/hardware/legs.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace chameleon {

using srf_engine::hardware::EStop;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}  // namespace

Legs::Legs(LegBoard& front, LegBoard& rear, const srf_engine::UrdfRobot& urdf) : boards_{&front, &rear} {
  for (std::size_t b = 0; b < 2; ++b) {
    sent_[b].fill(kNaN);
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

void Legs::write(const Targets& targets, double time) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (e_stop_ == EStop::ReleaseTorque) {  // again and again: a board that was plugged in again has its torque on
    if (time - let_go_at_ < 0.5) return;
    let_go_at_ = time;
    for (auto* board : boards_) board->send_torque(false);
    return;
  }
  const bool together = is_connected();
  for (std::size_t b = 0; b < 2; ++b) {
    if (!boards_[b]->is_connected()) {
      sent_[b].fill(kNaN);  // it may have been without power: it stays where it is until "stand"
      continue;
    }
    for (std::size_t i = 0; together && !e_stop_ && i < LegBoard::kMotors; ++i)  // two legs do not walk on alone
      if (std::isfinite(targets[b][i])) sent_[b][i] = std::clamp(targets[b][i], limits_[b][i][0], limits_[b][i][1]);
    if (std::any_of(sent_[b].begin(), sent_[b].end(), [](double one) { return std::isfinite(one); })) boards_[b]->send(sent_[b]);
  }
}

void Legs::e_stop(EStop level) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (e_stop_ == level || e_stop_ == EStop::ReleaseTorque) return;  // holding does not give the torque back
  e_stop_ = level;
  if (level == EStop::HoldTorque) return;  // write() goes on telling the last targets
  for (std::size_t b = 0; b < 2; ++b) sent_[b].fill(kNaN), boards_[b]->send_torque(false);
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
