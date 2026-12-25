#pragma once
// artifacts/<로봇>/configs/app.yaml 에서 이 앱이 쓰는 것. configs.leader_follower 가 있으면 그 로봇은 팔로워다.
#include <arpa/inet.h>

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
  std::string bind = "127.0.0.1";                                 // 시뮬 App 을 여는 주소 (open_to)

  // --bind ADDRESS: 다른 기기에도 연다. 누가 붙어도 되나는 app.yaml 의 network.security · clients 가 정한다
  void open_to(const std::string& address) {
    in_addr parsed{};
    if (inet_pton(AF_INET, address.c_str(), &parsed) != 1) throw std::invalid_argument("--bind 는 IPv4 주소다 (127.0.0.1 · 0.0.0.0 …): " + address);
    bind = address;
  }

  static RobotConfig load(const std::string& path) {
    RobotConfig out;
    out.app = srf_engine::AppConfig::load(path);
    if (const auto file = out.app.config("leader_follower")) {
      const auto& leader = (*file)["leader"];
      if (!leader["token_file"].is_null()) throw std::runtime_error("leader_follower.yaml 의 leader.token_file 은 없앴다 — 리더의 공개키를 leader.public_key 에, 내 비밀키는 app.yaml 의 network.key_file 에");
      out.leader = srf_engine::net::PeerServer(leader["host"].as_string("127.0.0.1") + ":" + std::to_string(leader["port"].as_int(9000)), leader["public_key"].as_string());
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
//   own: 이 로봇의 app.yaml — 그 비밀키로 붙는다. 보안을 켰으면 리더의 network.clients 에 leader_link 의 줄이 있어야 한다
//   security: 안 주면 own 의 network.security, 그것도 없으면 열쇠가 있으면 켬 (붙기만 하는 App)
inline std::unique_ptr<srf_engine::Context> make_leader_link(srf_engine::net::PeerServer leader, std::shared_ptr<srf_engine::TimeSource> time_source, const srf_engine::AppConfig& own = {}, std::optional<bool> security = {}) {
  srf_engine::net::PeerNetworkOptions mine;
  if (!security && !own.security() && !leader.public_key.empty()) security = true;
  own.add_tool_network(mine, false, security);
  srf_engine::Context::Options options;
  options.network.secret_key = mine.secret_key;
  options.network.security = mine.security;
  options.network.encrypt = mine.encrypt;
  options.name = options.network.name = "leader_link";  // viz 의 App 목록에서 로봇 (follower) 뒤에 온다 — 앞에 오면 처음 대상으로 잡힌다
  options.time_source = std::move(time_source);
  options.network.servers.push_back(std::move(leader));
  options.network.trust_known_apps = true;  // 보기만 한다
  return std::make_unique<srf_engine::Context>(std::move(options));
}

}  // namespace physical_ai
