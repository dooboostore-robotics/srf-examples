// physical_ai_set [--server HOST:PORT] SERVICE true|false — 로봇의 SetBool 서비스를 부르고 답을 찍는다 (거절하면 까닭과 함께 1 로 끝난다)
//   (srf service call 은 글을 주고받는 서비스만 부른다)
#include <chrono>
#include <cstdio>
#include <exception>
#include <string>
#include <thread>

#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/keys.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/util/args.hpp"

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  const std::string robot = args.get("--server", "127.0.0.1:9000");
  try {
    const std::string secret = srf_engine::net::key_argument(args), server_key = args.get("--server-key", "");
    const auto words = args.positional();
    if (args.help() || words.size() != 2 || (words[1] != "true" && words[1] != "false") || !args.unknown().empty()) {
      std::fprintf(stderr, "usage: physical_ai_set [--server HOST:PORT] [--key-file FILE --server-key KEY] SERVICE true|false\n"
                           "  --server  붙을 App (예: --server pak.local:9000). 안 주면 127.0.0.1:9000\n"
                           "  리더 (:9000)     arm/set_torque · wheel/set_torque\n"
                           "  팔로워 (:9001)   leader_follower/enable_arm · leader_follower/enable_base · arm/set_torque · wheel/set_torque\n");
      return args.help() ? 0 : 2;
    }
    srf_engine::Context::Options options;
    options.name = options.network.name = "physical_ai_set";
    options.network.secret_key = secret;
    options.network.servers.emplace_back(robot, server_key);
    srf_engine::AppConfig().add_tool_network(options.network, false);  // 열쇠를 줬으면 보안 켬, 안 줬으면 끔
    srf_engine::Context context(options);
    const auto has = [&] {
      for (const auto& service : context.peer_network()->remote_services())
        if (service == words[0]) return true;
      return false;
    };
    for (int i = 0; i < 300 && !has(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (!has()) throw std::runtime_error(robot + " 에 " + words[0] + " 서비스가 없다 (3 초 기다렸다)");
    const auto reply = context.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(words[0], {words[1] == "true"});
    std::printf("%s: %s\n", reply.success ? "됐다" : "거절", reply.message.c_str());
    context.shutdown();
    return reply.success ? 0 : 1;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[set] %s\n", error.what());
    return 1;
  }
}
