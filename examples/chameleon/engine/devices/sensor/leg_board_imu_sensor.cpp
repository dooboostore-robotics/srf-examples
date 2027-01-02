#include "engine/devices/sensor/leg_board_imu_sensor.hpp"

#include <utility>

#include "srf_engine/qos.hpp"

namespace chameleon {

bool LegBoardImuSensor::read(double, double) {
  if (auto imu = board_.consume_imu()) {
    imu->header.stamp = now(), imu->header.frame_id = board_.name() + "_imu_link";
    context().topics().publish(board_.name() + "/imu", std::move(*imu), srf_engine::QOS_SENSOR_DATA, node_);
  }
  return board_.is_connected();
}

}  // namespace chameleon
