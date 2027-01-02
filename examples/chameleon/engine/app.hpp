#pragma once
// Opening the app: the same for real and simulator. The app listens, viewers and the srf command attach to it
#include <cstdint>
#include <filesystem>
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

// The shape of the body, configs/robots/chameleon_description: real, simulator and the viewers have the same
inline std::string read_urdf(const srf_engine::AppConfig& config) {
  const auto path = srf_engine::resolve_package_uri(config.packages(), "package://chameleon_description/urdf/chameleon.urdf");
  if (!path) throw std::runtime_error("chameleon_description was not found (packages in app.yaml)");
  std::stringstream text;
  text << std::ifstream(*path).rdbuf();
  if (text.str().empty()) throw std::runtime_error("cannot read " + *path);
  return text.str();
}

// The folder of the learned walk (configs/walk.yaml). Empty: there is none yet
inline std::string policy_folder(const srf_engine::AppConfig& config, const std::string& config_file) {
  const auto walk = config.config("walk");
  if (!walk || (*walk)["policy"].as_string().empty()) return {};
  const auto folder = (std::filesystem::absolute(config_file).parent_path() / (*walk)["policy"].as_string()).lexically_normal().string();
  return std::filesystem::exists(folder + "/policy.yaml") ? folder : std::string();
}

}  // namespace chameleon
