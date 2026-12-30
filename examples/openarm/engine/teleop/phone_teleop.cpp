#include "engine/teleop/phone_teleop.hpp"

#include <stdexcept>
#include <string>

namespace openarm {
namespace {

srf_engine::Json part(const srf_engine::AppConfig& config, const std::string& name) {
  auto found = config.config(name);
  if (!found) throw std::runtime_error("'" + name + "' is not in configs of the app.yaml");
  return *found;
}

}  // namespace

PhoneTeleop::PhoneTeleop(srf_engine::Context& context, const srf_engine::AppConfig& config, const openarm_srf::ArmsConfig& arms, const openarm_srf::ArmCheck& check)
    : phones_(context, part(config, "phones"), part(config, "sensor_stream")), teleop_(context, part(config, "teleop"), arms, check) {}

}  // namespace openarm
