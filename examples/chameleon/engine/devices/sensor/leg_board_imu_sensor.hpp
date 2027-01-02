#pragma once
// The IMU of one leg board: what the board read last goes out as "<board>/imu", in the frame "<board>_imu_link"
#include "engine/hardware/leg_board.hpp"
#include "srf_engine/device/sensor.hpp"

namespace chameleon {

class LegBoardImuSensor final : public srf_engine::device::Sensor {
 public:
  LegBoardImuSensor(srf_engine::Context& context, LegBoard& board, std::string node) : Sensor(context), board_(board), node_(std::move(node)) {}  // node: the one that the topic belongs to

  [[nodiscard]] bool is_connected() const override { return board_.is_connected(); }
  bool read(double time, double period) override;

 private:
  LegBoard& board_;  // Legs starts and stops it
  std::string node_;
};

}  // namespace chameleon
