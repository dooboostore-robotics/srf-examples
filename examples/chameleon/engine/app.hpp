#pragma once
// Opening the app: the same for real and simulator. The app listens, viewers and the srf command attach to it
#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "engine/engine.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/util/yaml.hpp"

namespace chameleon {

inline srf_engine::Context::Options app_options(const srf_engine::AppConfig& config, const std::string& name, const std::string& host, int port) {
  srf_engine::Context::Options options;
  options.name = options.network.name = name;
  options.packages = config.packages();
  options.remappings = Engine::remappings();
  options.network.host = host;
  options.network.port = static_cast<std::uint16_t>(port);
  options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";  // a cmd_vel from outside goes through twist_mux
  config.add_network(options.network);
  return options;
}

// The URDF named by configs/robots/chameleon.yaml
inline std::string read_urdf(const srf_engine::AppConfig& config) {
  const auto body = config.config("robot");
  const auto path = srf_engine::resolve_package_uri(config.packages(), body ? (*body)["urdf"].as_string() : std::string());
  if (!path) throw std::runtime_error("the urdf of configs.robot was not found (check packages in app.yaml)");
  std::stringstream text;
  text << std::ifstream(*path).rdbuf();
  if (text.str().empty()) throw std::runtime_error("cannot read " + *path);
  return text.str();
}

}  // namespace chameleon
