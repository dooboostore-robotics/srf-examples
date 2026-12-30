// 조장 하나. 드론 (App) 이 여기에 붙어 온다
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <thread>
#include <utility>

#include "srf_drone_swarm/nodes/swarm_leader_node.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/util/args.hpp"

namespace {
std::atomic<bool> g_stop{false};
}

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config")) {
    std::fprintf(stderr, "usage: swarm_leader --config secrets/leader1.yaml --name leader1 [--port 9001] [--bind 127.0.0.1] [--members 'drone.*'] [--color 1,0.55,0.1] [--alone 10]\n  --alone  seconds that a drone goes on with the plan after the last word from its leader\n");
    return args.help() ? 0 : 2;
  }
  std::signal(SIGINT, [](int) { g_stop = true; }), std::signal(SIGTERM, [](int) { g_stop = true; });
  try {
    srf_engine::Context::Options options;
    options.name = options.network.name = args.get("--name", "leader1");
    options.network.host = args.get("--bind", "127.0.0.1");
    options.network.port = static_cast<std::uint16_t>(args.get("--port", 9001));
    options.network.announce = false;
    options.network.trust_known_apps = true;  // 내가 붙어 가는 다른 조장의 계획도 받는다
    srf_engine::AppConfig::load(args.get("--config", "")).add_network(options.network);
    srf_drone_swarm::Vec3 color{1.0, 0.55, 0.1};
    if (std::sscanf(args.get("--color", "1,0.55,0.1").c_str(), "%lf,%lf,%lf", &color[0], &color[1], &color[2]) != 3) throw std::invalid_argument("--color r,g,b");
    srf_engine::App app(nullptr, options);
    {
      srf_drone_swarm::SwarmLeaderNode leader(app.context(), args.get("--members", "drone.*"), color, args.get("--alone", 10.0));
      std::printf("[%s] :%d\n", options.name.c_str(), app.context().peer_network()->port());
      std::fflush(stdout);
      while (!g_stop) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    app.shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[leader] %s\n", error.what());
    return 1;
  }
}
