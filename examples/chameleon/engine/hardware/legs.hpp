#pragma once
// The two boards as one device, because one E-STOP stops all four legs.
// Every target passes write() before it reaches a board, in this order: the E-STOP, are both boards there, the limits of the URDF, the amperes of the board
#include <array>
#include <atomic>
#include <mutex>
#include <optional>
#include <string>

#include "engine/hardware/amperes.hpp"
#include "engine/hardware/leg_board.hpp"
#include "srf_engine/urdf.hpp"

namespace chameleon {

class Legs final : public srf_engine::hardware::Hardware {
 public:
  using Targets = std::array<LegBoard::Targets, 2>;  // left, right

  Legs(LegBoard& left, LegBoard& right, const srf_engine::UrdfRobot& urdf);  // std::runtime_error when the URDF has not these joints

  [[nodiscard]] const std::array<LegBoard*, 2>& boards() const { return boards_; }
  [[nodiscard]] std::string joint(std::size_t board, std::size_t motor) const;  // FL_joint1 … FL_joint4, FL_gripper_left_joint, FR_…
  [[nodiscard]] bool ready() const;  // may the legs be moved: both boards are connected, every motor has told where it is, no E-STOP

  void write(const Targets& targets, double time);  // NaN: as before. time: s, of the control loop. Call it every cycle: a board that hears nothing for 1.5 s holds the sagged pose

  [[nodiscard]] double eased() const { return eased_; }  // 1: the last targets went out as they were told. Less: a board would have given more than it can, so its motors got only that part of the way, below 0 they had to let go

  void start() override;
  void stop() override;
  void connect() override;
  void disconnect() override;
  [[nodiscard]] bool is_connected() const override;  // both
  // HoldTorque: the legs stay as they are, the feet on the floor. ReleaseTorque: no motor has torque, THE CHAMELEON DROPS
  // The reset gives the torque back at the pose they have then, and nothing moves until the service "stand"
  void e_stop(srf_engine::hardware::EStop level = srf_engine::hardware::EStop::ReleaseTorque) override;
  void e_stop_reset() override;
  [[nodiscard]] std::optional<srf_engine::hardware::EStop> e_stop_level() const override;

 private:
  [[nodiscard]] LegBoard::Targets ease(std::size_t board, double dt, double& share);

  const std::array<LegBoard*, 2> boards_;
  std::array<std::array<std::array<double, 2>, LegBoard::kMotors>, 2> limits_{};
  mutable std::mutex mutex_;  // held while something is sent, so nothing slips out after e_stop() returned
  Targets sent_{}, out_{};  // as told, and as it went out
  std::array<std::array<Plan, LegBoard::kMotors>, 2> plans_{};
  double written_at_ = 0.0;
  std::optional<srf_engine::hardware::EStop> e_stop_;
  double let_go_at_ = -1e18;
  std::atomic<double> eased_{1.0};
};

}  // namespace chameleon
