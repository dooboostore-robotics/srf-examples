#pragma once
// artifacts/<로봇>/configs/app.yaml 에서 이 앱이 쓰는 것. configs.leader_follower 가 있으면 그 로봇은 팔로워다.
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_peer.hpp"

namespace physical_ai {

struct RobotConfig {
  srf_engine::AppConfig app;                                      // network · packages · configs
  std::optional<srf_engine::net::PeerServer> leader;              // 따라갈 리더 App 의 주소 (팔로워만)
  std::map<std::string, srf_engine::ParamValue> leader_follower;  // 노드 파라미터

  static RobotConfig load(const std::string& path) {
    RobotConfig out;
    out.app = srf_engine::AppConfig::load(path);
    if (const auto file = out.app.config("leader_follower")) {
      const auto& leader = (*file)["leader"];
      const std::string token = leader["token_file"].as_string();
      out.leader = srf_engine::net::PeerServer(
          leader["host"].as_string("127.0.0.1") + ":" + std::to_string(leader["port"].as_int(9000)),
          token.empty() ? std::string() : srf_engine::net::read_token_file((std::filesystem::path(path).parent_path() / token).string()));
      out.leader_follower = srf_engine::to_parameters((*file)["parameters"]);
    }
    return out;
  }
};

// 로봇의 URDF 본문. 못 읽으면 std::runtime_error
inline std::string read_urdf(const std::string& path = PHYSICAL_AI_URDF) {
  std::ostringstream text;
  text << std::ifstream(path).rdbuf();
  if (text.str().empty()) throw std::runtime_error("URDF 를 읽지 못했다: " + path);
  return text.str();
}

// 리더 App 만 보는 작은 App. 듣지 (listen) 않고 아무것도 내지 않는다 — 리더의 토픽이 이 로봇의 cmd_vel · tf 와 섞이지 않게 로봇 App 과 따로 둔다
inline std::unique_ptr<srf_engine::Context> make_leader_link(srf_engine::net::PeerServer leader, std::shared_ptr<srf_engine::TimeSource> time_source) {
  srf_engine::Context::Options options;
  options.name = options.network.name = "leader_link";  // viz 의 App 목록에서 로봇 (follower) 뒤에 온다 — 앞에 오면 처음 대상으로 잡힌다
  options.time_source = std::move(time_source);
  options.network.servers.push_back(std::move(leader));
  options.network.receive_from_known_apps = true;  // 보기만 한다
  return std::make_unique<srf_engine::Context>(std::move(options));
}

}  // namespace physical_ai
