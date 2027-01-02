#pragma once
// 로봇의 App 을 여는 법: 실기와 시뮬이 같다. 로봇이 서버고 twin · 웹이 여기로 붙는다
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/util/yaml.hpp"

namespace twin_test {

inline srf_engine::Context::Options robot_app(const srf_engine::AppConfig& config, const std::string& name, const std::string& host, int port) {
  srf_engine::Context::Options options;
  options.name = options.network.name = name;
  options.packages = config.packages();
  options.network.host = host;
  options.network.port = static_cast<std::uint16_t>(port);
  options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";  // 밖에서 온 cmd_vel 은 twist_mux 를 거친다
  config.add_network(options.network);
  return options;
}

inline std::string read_file(const std::string& path) {
  std::ifstream file(path);
  std::stringstream text;
  text << file.rdbuf();
  if (text.str().empty()) throw std::runtime_error(path + ": 읽지 못했다");
  return text.str();
}

// configs/simulator/robots/turtlebot.yaml 이 가리키는 URDF 본문
inline std::string read_robot_urdf(const srf_engine::AppConfig& config) {
  const auto robot = config.config("robot");
  const auto path = srf_engine::resolve_package_uri(config.packages(), robot ? (*robot)["urdf"].as_string() : std::string());
  if (!path) throw std::runtime_error("configs 의 robot 에 적힌 urdf 를 풀지 못했다 (packages 를 본다)");
  return read_file(*path);
}

}  // namespace twin_test
