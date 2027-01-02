#pragma once
// configs/drone.yaml
#include <cmath>
#include <stdexcept>
#include <string>

#include "real/hardware/mavlink/mavlink.hpp"
#include "srf_engine/config_file.hpp"

namespace swarm {

struct DroneConfig {
  mavlink::Origin origin;
  double top_speed = 2.5;
  static DroneConfig load(const std::string& path) {
    const auto file = srf_engine::load_config_file(path, {});
    file.only({"origin", "top_speed"});
    const auto origin = file.map("origin");
    origin.only({"latitude", "longitude", "altitude"});
    const auto latitude = origin.number("latitude"), longitude = origin.number("longitude"), altitude = origin.number("altitude");
    if (!latitude || !longitude || !altitude || std::abs(*latitude) > 80.0 || std::abs(*longitude) > 180.0) throw std::runtime_error(path + ": origin needs latitude, longitude and altitude");
    return {{*latitude, *longitude, *altitude}, file.number("top_speed").value_or(2.5)};
  }
};

}  // namespace swarm
