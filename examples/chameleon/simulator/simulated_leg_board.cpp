#include "simulator/simulated_leg_board.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "srf_simulator/robot_slot.hpp"

namespace chameleon {

namespace {
constexpr double kFingerForce = 10.0;  // N, max_force of the fingers in configs/robots/chameleon.yaml
}

SimulatedLegBoard::SimulatedLegBoard(std::string name, std::array<std::string, 2> legs, bool with_imu, Beep beep)
    : LegBoard(name, std::move(legs)), SimPlugin({"chameleon.opencr_" + name, "OpenCR " + name + " (simulated)", "1.0", {"ArmMount", "DriveMount"}}), with_imu_(with_imu), beep_(std::move(beep)) {}

void SimulatedLegBoard::initialize(srf_simulator::SimHost&, srf_simulator::RobotSlot& slot) {
  auto* mount = slot.mount<srf_simulator::mounts::ArmMount>();
  const auto names = mount != nullptr ? mount->arm_joints() : std::vector<std::string>{};
  const auto find = [&](const std::string& joint) {
    const auto at = std::find(names.begin(), names.end(), joint);
    if (at == names.end()) throw std::runtime_error("the simulated body has no motor for " + joint + " (legs.joints in configs/robots/chameleon.yaml)");
    return static_cast<std::size_t>(at - names.begin());
  };
  count_ = names.size();
  for (std::size_t leg = 0; leg < 2; ++leg) {
    for (std::size_t i = 0; i < 4; ++i) place_[leg * kPerLeg + i] = find(legs()[leg] + "_joint" + std::to_string(i + 1));
    place_[leg * kPerLeg + 4] = find(legs()[leg] + "_gripper_left_joint");
    other_finger_[leg] = find(legs()[leg] + "_gripper_right_joint");
  }
  arm_.store(mount);
  if (!with_imu_) return;
  imu_source_ = slot.mount<srf_simulator::mounts::DriveMount>();
  if (imu_source_ == nullptr) throw std::runtime_error("the simulated body has no IMU");
  imu_source_->set_imu_callback([this](const srf_engine::msgs::Imu& imu) {
    const std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_ = imu;
  });
}

void SimulatedLegBoard::shutdown() {
  if (imu_source_ != nullptr) imu_source_->set_imu_callback({}), imu_source_ = nullptr;
  arm_.store(nullptr);
}

LegBoard::Motors SimulatedLegBoard::motors() const {
  Motors out{};
  const auto* arm = arm_.load();
  if (arm == nullptr || !connected_.load()) return out;
  const auto now = arm->arm_state();
  if (now.position.size() < count_) return out;
  for (std::size_t i = 0; i < kMotors; ++i) {
    const auto at = place_[i];
    out[i].position = now.position[at], out[i].velocity = now.velocity[at];
    if (i % kPerLeg == 4) out[i].current = 0.598 * std::min(1.0, std::abs(now.effort[at]) / kFingerForce);  // on a thing the current stands at the limit of the firmware (0.6 A)
    else out[i].current = now.effort[at] / 1.8;  // A: torque constant of the XM430-W350, as the simulated OpenCR of opencr-srf
  }
  return out;
}

void SimulatedLegBoard::send(const Targets& targets) {
  std::vector<double> command(count_, std::numeric_limits<double>::quiet_NaN());
  for (std::size_t i = 0; i < kMotors; ++i) command[place_[i]] = targets[i];
  for (std::size_t leg = 0; leg < 2; ++leg) command[other_finger_[leg]] = targets[leg * kPerLeg + 4];
  if (auto* arm = arm_.load(); arm != nullptr && connected_.load()) arm->set_arm_command(command);
}

void SimulatedLegBoard::send_torque(bool enabled) {
  auto* arm = arm_.load();
  if (arm == nullptr || !connected_.load()) return;
  for (const auto at : place_) arm->set_arm_joint_torque(at, enabled);
  for (const auto at : other_finger_) arm->set_arm_joint_torque(at, enabled);
}

std::optional<srf_engine::msgs::Imu> SimulatedLegBoard::consume_imu() {
  const std::lock_guard<std::mutex> lock(imu_mutex_);
  return std::exchange(imu_, std::nullopt);
}

}  // namespace chameleon
