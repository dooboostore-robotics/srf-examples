#pragma once
// App 을 여는 법: 실기와 시뮬이 같다. 이 App 이 서버고 화면 · twin 이 여기로 붙는다
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "engine/engine.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"

namespace manipulator {

inline srf_engine::Context::Options app_options(const srf_engine::AppConfig& config, const std::string& name, const std::string& host, int port) {
  srf_engine::Context::Options options;
  options.name = options.network.name = name;
  options.packages = config.packages();
  options.network.host = host;
  options.network.port = static_cast<std::uint16_t>(port);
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

// configs/simulator/robots/arm.yaml 이 가리키는 URDF 본문
inline std::string read_urdf(const srf_engine::AppConfig& config) {
  const auto arm = config.config("robot");
  const auto path = srf_engine::resolve_package_uri(config.packages(), arm ? (*arm)["urdf"].as_string() : std::string());
  if (!path) throw std::runtime_error("configs 의 robot 에 적힌 urdf 를 풀지 못했다 (packages 를 본다)");
  return read_file(*path);
}

// 실기와 시뮬이 같은 것: URDF · SRDF · 계획 설정 (manipulation = configs 의 이름). 그리퍼 가림은 부르는 쪽이 정한다
inline EngineOptions engine_options(const srf_engine::AppConfig& config, const std::string& config_file, const std::string& manipulation) {
  EngineOptions o;
  o.robot_description = read_urdf(config);
  o.robot_description_semantic = read_file(*srf_engine::resolve_package_uri(config.packages(), "package://manipulator_description/srdf/manipulator.srdf"));
  o.manipulation = config.config(manipulation).value();
  o.configs_directory = std::filesystem::absolute(config_file).parent_path().string();
  return o;
}

}  // namespace manipulator
