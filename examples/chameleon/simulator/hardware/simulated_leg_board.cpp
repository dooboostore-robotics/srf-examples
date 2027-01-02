#include "simulator/hardware/simulated_leg_board.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "srf_simulator/robot_slot.hpp"

namespace chameleon {

namespace {
constexpr int kRest = 200;              // messages of the IMU: 2 s
constexpr double kBeside = -0.080;      // m, y: from left_imu_link to right_imu_link in the URDF
constexpr double kFingerForce = 10.0;  // N, max_force of the fingers in configs/simulator/robots/chameleon.yaml
}

SimulatedLegBoard::SimulatedLegBoard(std::string name, std::array<std::string, 2> legs, Beep beep, SimulatedLegBoard* imu_of)
    : LegBoard(name, std::move(legs)), SimPlugin({"chameleon.opencr_" + name, "OpenCR " + name + " (simulated)", "1.0", {"ArmMount", "DriveMount"}}), beep_(std::move(beep)), imu_of_(imu_of) {}

void SimulatedLegBoard::initialize(srf_simulator::SimHost&, srf_simulator::RobotSlot& slot) {
  auto* mount = slot.mount<srf_simulator::mounts::ArmMount>();
  const auto names = mount != nullptr ? mount->arm_joints() : std::vector<std::string>{};
  const auto find = [&](const std::string& joint) {
    const auto at = std::find(names.begin(), names.end(), joint);
    if (at == names.end()) throw std::runtime_error("the simulated body has no motor for " + joint + " (legs.joints in configs/simulator/robots/chameleon.yaml)");
    return static_cast<std::size_t>(at - names.begin());
  };
  count_ = names.size();
  for (std::size_t leg = 0; leg < 2; ++leg) {
    for (std::size_t i = 0; i < 4; ++i) place_[leg * kPerLeg + i] = find(legs()[leg] + "_joint" + std::to_string(i + 1));
    place_[leg * kPerLeg + 4] = find(legs()[leg] + "_gripper_left_joint");
    other_finger_[leg] = find(legs()[leg] + "_gripper_right_joint");
  }
  arm_.store(mount);
  if (imu_of_ != nullptr) return imu_of_->feels_too_.store(this);
  imu_source_ = slot.mount<srf_simulator::mounts::DriveMount>();
  if (imu_source_ == nullptr) throw std::runtime_error("the simulated body has no IMU");
  imu_source_->set_imu_callback([this](const srf_engine::msgs::Imu& imu) {
    feel(imu);
    if (auto* other = feels_too_.load()) other->feel(beside(imu));
  });
}

// What the other board feels: it turns alike, but 8 cm to the right it is pushed differently, a + α x r + ω x (ω x r). ponytail: with the same noise, the body of srf-simulator has one IMU
srf_engine::msgs::Imu SimulatedLegBoard::beside(srf_engine::msgs::Imu imu) {
  const auto& w = imu.angular_velocity;
  const double dt = imu.header.stamp - last_stamp_, x = dt > 0.0 && dt < 0.1 ? (w.x - last_turning_.x) / dt : 0.0, z = dt > 0.0 && dt < 0.1 ? (w.z - last_turning_.z) / dt : 0.0;
  last_stamp_ = imu.header.stamp, last_turning_ = w;
  auto& a = imu.linear_acceleration;
  a = {a.x - z * kBeside + w.x * w.y * kBeside, a.y - (w.x * w.x + w.z * w.z) * kBeside, a.z + x * kBeside + w.y * w.z * kBeside};
  return imu;
}

void SimulatedLegBoard::feel(const srf_engine::msgs::Imu& imu) {
  const std::lock_guard<std::mutex> lock(imu_mutex_);
  auto& turning = (imu_ = imu)->angular_velocity;
  if (rested_ < kRest) {  // as the firmware after power on (gyro_cali_start): at rest it measures what the gyro is off by, and says nothing yet
    ++rested_, off_.x += turning.x / kRest, off_.y += turning.y / kRest, off_.z += turning.z / kRest;
    return imu_.reset();
  }
  turning = {turning.x - off_.x, turning.y - off_.y, turning.z - off_.z};
}

void SimulatedLegBoard::shutdown() {
  if (imu_of_ != nullptr) imu_of_->feels_too_.store(nullptr);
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
  auto now = std::exchange(imu_, std::nullopt);
  return is_connected() ? now : std::nullopt;
}

}  // namespace chameleon
