// 진짜 역할 (truth): 물리값이 보통 값에서 어긋난 시뮬 팔. 동작 하나를 창 없이 가장 빨리 하고 녹화한다. 진짜 팔에 이 동작을 시키는 프로그램은 아직 없다
//   twin_truth --config configs/app.yaml --seed N --answers DIR --motion arm|check --record FILE.mcap
//   어긋난 값은 --answers/physics.yaml 에만 쓴다: 채점 (twin_score) 만 읽는다. 값을 뽑는 함수는 이 파일에만 있다
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <string>

#include "engine/app.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/random.hpp"
#include "twin/motion.hpp"
#include "twin/physics.hpp"

namespace {
using namespace manipulator;

twin::Values draw(std::uint32_t seed) {
  srf_engine::Random random(seed * 7919U + 17U);
  auto out = twin::typical();
  for (std::size_t i = 0; i < out.size(); ++i) out[i] += random.uniform(-1.7, 1.7) * twin::kPhysics[i].spread;  // 고르게 (표준편차가 폭과 같다)
  out[twin::kCommandDelay] = std::round(out[twin::kCommandDelay] * 100.0) / 100.0;                                // OpenCR 루프 10 ms
  return out;
}

int run(const srf_engine::Args& args) {
  const std::string config = args.get("--config", ""), answers = args.get("--answers", ""), name = args.get("--motion", ""), record = args.get("--record", "");
  const auto seed = static_cast<std::uint32_t>(args.get("--seed", 0));
  if (args.help() || config.empty() || answers.empty() || name.empty() || record.empty() || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: twin_truth --config configs/app.yaml --seed N --answers DIR --motion arm|check --record FILE.mcap\n");
    return args.help() ? 0 : 2;
  }
  sim::SimulationOptions options;
  options.config = config, options.camera = false, options.seed = seed, options.record = record;
  options.physics = twin::to_config(draw(seed), read_urdf(srf_engine::AppConfig::load(config)));
  std::filesystem::create_directories(answers);
  options.physics->save(answers + "/physics.yaml", "숨긴 물리값: 채점만 읽는다");

  sim::Simulation simulation(options);
  simulation.app().context().parameters().set("opencr", "control_read_period", twin::kReadingPeriod);  // 실기 펌웨어
  simulation.start_quiet();
  auto commands = twin::motion(name);
  twin::settle(simulation, commands.arm.front().second, 2.0);
  const double begin = simulation.world().time(), end = begin + commands.end() + 1.5;
  twin::Player player(std::move(commands), simulation.app().context());
  while (simulation.world().time() < end) player.play(simulation.world().time() - begin), simulation.step();
  std::printf("[truth] %s: %.0f s → %s\n", name.c_str(), end - begin, record.c_str());
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    return run(srf_engine::Args(argc, argv));
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[truth] %s\n", error.what());
    return 1;
  }
}
