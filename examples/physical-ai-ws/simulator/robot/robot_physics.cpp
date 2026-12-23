#include "robot/robot_physics.hpp"

#include <stdexcept>

#include "srf_engine/util/yaml.hpp"

namespace physical_ai::sim {

RobotPhysics RobotPhysics::load(const std::string& path) {
  RobotPhysics out;
  const auto file = srf_engine::yaml::load(path);
  for (const auto& [name, value] : file.as_object()) {
    std::size_t i = 0;
    while (i < kPhysicsCount && name != kPhysics[i].name) ++i;
    if (i == kPhysicsCount) throw std::runtime_error(path + ": 모르는 물리값 " + name);
    out[i] = value.as_double();
  }
  return out;
}

void RobotPhysics::save(const std::string& path, const std::string& header) const {
  srf_engine::Json file = srf_engine::Json::object();
  for (std::size_t i = 0; i < kPhysicsCount; ++i) file[kPhysics[i].name] = value[i];
  srf_engine::yaml::save(file, path, header);
}

}  // namespace physical_ai::sim
