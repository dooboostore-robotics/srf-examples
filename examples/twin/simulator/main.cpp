// 시뮬레이터 app: 실기 노릇을 한다. twin-meter 가 여기에 붙어 재고, 잰 세상과 몸도 여기서 연다 (./run-simulator.sh)
#include <unistd.h>

#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "simulator/app.hpp"

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--headless", "--no-noise"});
  if (args.help() || !args.value("--config") || !args.value("--world")) {
    std::fprintf(stderr, "usage: simulator --config configs/app.yaml --world configs/simulator/worlds/room.yaml [--measurements artifacts/twin-meter [--measured DATE_TIME|last]] [--name NAME] [--port 9000] [--bind 127.0.0.1] [--artifacts artifacts] [--speed 1] [--no-noise] [--headless]\n"
                         "  --measured: --world 대신 twin-meter 가 잰 세상과 몸을 연다\n");
    return args.help() ? 0 : 2;
  }
  try {
    const auto next = twin_test::run_simulator(argc, argv, args);
    if (!next) return 0;
    std::vector<std::string> again;  // 다른 세상으로 처음부터 다시 켠다
    for (int i = 0; i < argc; ++i) {
      if (std::string(argv[i]) == "--measured") ++i;
      else again.emplace_back(argv[i]);
    }
    if (!next->empty()) again.insert(again.end(), {"--measured", *next});
    std::vector<char*> words;
    for (auto& one : again) words.push_back(one.data());
    words.push_back(nullptr);
    execv(words[0], words.data());
    std::perror("[simulator] 다시 켜지 못했다");
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[simulator] %s\n", error.what());
  }
  return 1;
}
