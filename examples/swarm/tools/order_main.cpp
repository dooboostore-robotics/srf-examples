// 명령 하나 (표준 입력의 JSON, engine/flight.hpp 의 Plan) 를 붙은 조장들에게 보내고 끝난다.   swarm_order --config secrets/viz.yaml < order.json
#include <chrono>
#include <cstdio>
#include <exception>
#include <iostream>
#include <iterator>
#include <string>
#include <thread>

#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/util/args.hpp"

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config")) {
    std::fprintf(stderr, "usage: swarm_order --config secrets/viz.yaml < order.json\n");
    return args.help() ? 0 : 2;
  }
  try {
    const std::string text{std::istreambuf_iterator<char>(std::cin), {}};
    srf_engine::Context::Options options;
    options.name = options.network.name = "swarm_viz";
    options.network.trust_known_apps = true;
    srf_engine::AppConfig::load(args.get("--config", "")).add_tool_network(options.network, false, std::nullopt);
    srf_engine::App app(nullptr, options);
    for (int i = 0; app.context().peer_network()->peers().empty(); ++i) {
      if (i == 100) throw std::runtime_error("no leader answers");
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));  // 구독을 서로 알릴 때까지
    app.context().topics().publish("swarm/order", srf_engine::msgs::String{text}, srf_engine::QOS_KEEP_ALL);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));  // 나갈 때까지
    app.shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[order] %s\n", error.what());
    return 1;
  }
}
