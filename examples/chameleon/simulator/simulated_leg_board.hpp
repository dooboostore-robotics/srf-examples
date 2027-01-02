#pragma once
// A simulated OpenCR with two arms: the same LegBoard as the real one, on ten motors of the body in the simulator
#include <atomic>
#include <functional>
#include <mutex>
#include <vector>

#include "engine/hardware/leg_board.hpp"
#include "srf_simulator/mounts/arm_mount.hpp"
#include "srf_simulator/mounts/drive_mount.hpp"
#include "srf_simulator/sim_plugin.hpp"

namespace chameleon {

class SimulatedLegBoard final : public LegBoard, public srf_simulator::SimPlugin {
 public:
  using Beep = std::function<void(int hertz, int milliseconds)>;
  SimulatedLegBoard(std::string name, std::array<std::string, 2> legs, bool with_imu, Beep beep = {});  // beep: where its buzzer is heard
  ~SimulatedLegBoard() override { shutdown(); }

  void initialize(srf_simulator::SimHost& host, srf_simulator::RobotSlot& slot) override;
  void shutdown() override;

  void start() override { connect(); }
  void stop() override { disconnect(); }
  void connect() override { connected_.store(true); }
  void disconnect() override { connected_.store(false); }  // as if the cable was pulled: the motors keep their last target
  [[nodiscard]] bool is_connected() const override { return connected_.load() && arm_.load() != nullptr; }

  [[nodiscard]] Motors motors() const override;
  void send(const Targets& targets) override;
  void send_torque(bool enabled) override;
  void beep(int hertz, int milliseconds) override { if (beep_ && is_connected()) beep_(hertz, milliseconds); }
  [[nodiscard]] std::optional<srf_engine::msgs::Imu> consume_imu() override;
  [[nodiscard]] double battery() const override { return std::numeric_limits<double>::quiet_NaN(); }  // the simulator has no battery

 private:
  const bool with_imu_;
  const Beep beep_;
  std::atomic<srf_simulator::mounts::ArmMount*> arm_{nullptr};
  srf_simulator::mounts::DriveMount* imu_source_ = nullptr;
  std::array<std::size_t, kMotors> place_{};       // motor → its place in the mount
  std::array<std::size_t, 2> other_finger_{};      // one motor moves both fingers
  std::size_t count_ = 0;
  std::atomic<bool> connected_{false};
  std::mutex imu_mutex_;
  std::optional<srf_engine::msgs::Imu> imu_;
};

}  // namespace chameleon
