// 노드의 상태를 보고 바꾼다: ROS 2 의 "ros2 lifecycle get · set" (./run-lifecycle.sh)
#include <chrono>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <string>
#include <thread>

#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/lifecycle/lifecycle_service_client.hpp"
#include "srf_engine/util/args.hpp"

namespace {
using namespace std::chrono_literals;

int run(const srf_engine::Args& args) {
  const auto words = args.positional();
  const bool set = words.size() == 3 && words[0] == "set";
  if (!set && !(words.size() == 2 && words[0] == "get")) throw std::invalid_argument("expected: get <node>, or set <node> <configure | activate | deactivate | cleanup | shutdown>");
  const auto config = srf_engine::AppConfig::load(args.get("--config"));
  const std::string server = args.get("--server", "127.0.0.1:9000"), node = words[1];
  if (!args.unknown().empty()) throw std::invalid_argument("unknown argument: " + args.unknown().front());

  srf_engine::Context::Options options;
  options.name = options.network.name = "lifecycle";
  options.network.servers.emplace_back(server);
  options.network.trust_known_apps = true;
  config.add_tool_network(options.network, false);
  srf_engine::Context context(options);
  srf_engine::LifecycleServiceClient client(context, node);
  const auto until = std::chrono::steady_clock::now() + 5s;
  while (context.services().owners(node + "/get_state").empty()) {
    if (std::chrono::steady_clock::now() > until) throw std::runtime_error("no node " + node + " with states at " + server);
    std::this_thread::sleep_for(20ms);
  }
  const auto why = set ? client.change_state(words[2]) : std::string();
  const auto state = client.get_state();
  std::printf("%s [%d]%s\n", state.label.c_str(), static_cast<int>(state.id), why.empty() ? "" : (": " + words[2] + " did not succeed: " + why).c_str());
  return why.empty() ? 0 : 1;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config")) {
    std::fprintf(stderr, "usage: lifecycle --config configs/app.yaml [--server 127.0.0.1:9000] get openarm | set openarm activate\n");
    return args.help() ? 0 : 2;
  }
  try {
    return run(args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[lifecycle] %s\n", error.what());
    return 1;
  }
}
