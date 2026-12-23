// physical_ai_replay FILE.mcap [--command-delay SEC] [--status-period SEC] [--no-desk]
//   녹화의 팔로워 명령을 시뮬 팔로워에 되틀어 관절 · 바퀴가 얼마나 다르게 움직였는지 찍는다 (simulator/replay.hpp)
#include <cstdio>
#include <exception>

#include "replay.hpp"
#include "srf_engine/util/args.hpp"

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--no-desk"});
  physical_ai::sim::SimulationOptions options;
  options.desk = !args.flag("--no-desk");
  options.status_period = args.get("--status-period", options.status_period);
  const double delay = args.get("--command-delay", 0.0);
  if (args.help() || args.positional().size() != 1 || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: physical_ai_replay FILE.mcap [--command-delay SEC] [--status-period SEC] [--no-desk]\n");
    return args.help() ? 0 : 2;
  }
  try {
    std::printf("%s\n%s", args.positional().front().c_str(), physical_ai::sim::replay(args.positional().front(), options, delay).text().c_str());
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[replay] %s\n", error.what());
    return 1;
  }
  return 0;
}
