// 시뮬레이터 app: 물리 속의 OpenArm 에 진짜와 같은 노드를 돌린다 (engine/robot). 진실 화면 창이 뜬다, --headless 면 창 없이. 로봇이 보낸 값의 화면은 run-viz-web.sh
#include <QApplication>

#include <pthread.h>

#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

#include "engine/robot.hpp"
#include "engine/teleop/phone_teleop.hpp"
#include "openarm_srf/arms/arms_config.hpp"
#include "openarm_srf/simulator/hardware/simulated_openarm_hardware.hpp"
#include "simulator/truth_window.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/simulator.hpp"

namespace {

int run(int argc, char** argv, const srf_engine::Args& args) {
  const bool headless = args.flag("--headless");
  sigset_t stop;
  sigemptyset(&stop), sigaddset(&stop, SIGINT), sigaddset(&stop, SIGTERM);
  if (headless) pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // 스레드를 만들기 전에: 아래 sigwait 가 받는다
  std::unique_ptr<QApplication> application;
  if (!headless) application = std::make_unique<QApplication>(argc, argv);

  const auto config = srf_engine::AppConfig::load(args.get("--config"));
  srf_engine::Context::Options options;
  options.name = options.network.name = args.get("--name", "openarm");
  options.network.host = args.get("--bind", "127.0.0.1");
  options.network.port = static_cast<std::uint16_t>(args.get("--port", 9000));
  options.network.announce = options.network.host != "127.0.0.1";  // 밖에서 못 붙는 문은 밖에 알리지 않는다
  config.add_network(options.network);
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  const std::string world_file = args.get("--world");
  if (!args.unknown().empty()) throw std::runtime_error("unknown argument: " + args.unknown().front());

  const auto paths = srf_simulator::with_simulator_package(config.paths());
  const auto settings = srf_simulator::WorldConfig::load(world_file, paths);
  if (settings.robots.size() != 1) throw std::runtime_error(world_file + ": one robot is needed");
  srf_simulator::World world(settings, srf_simulator::robots::make_robot);
  auto& body = dynamic_cast<srf_simulator::robots::ArmRobot&>(*world.find(settings.robots.front().name));
  body.set_manual_arm(false);  // 처음부터 제어기의 명령을 듣는다

  const auto arms = openarm_srf::ArmsConfig::load(config);
  const openarm_srf::ArmCheck check(arms);
  srf_engine::App app(nullptr, options);
  openarm_srf::simulator::SimulatedOpenArmHardware device(arms.joints());
  srf_simulator::Simulator simulator(world);
  simulator.add_plugin(device, simulator.add_robot(body, app));
  openarm::Robot robot(app.context(), device, arms, check, openarm::Robot::Start::Active);  // 차렷 (모든 관절 0) 자세로, 힘을 준 채 시작한다
  const openarm::PhoneTeleop phones(app.context(), config, arms, check);
  std::unique_ptr<openarm::simulator::TruthWindow> window;
  if (!headless) window = std::make_unique<openarm::simulator::TruthWindow>(simulator, app.context(), body, settings.robots.front().object);
  simulator.start();
  robot.start();
  std::printf("[simulator] %s:%d · %zu motors · %s\n", options.network.host.c_str(), args.get("--port", 9000), device.joints().size(), world_file.c_str());
  std::fflush(stdout);
  if (headless) {
    int signal = 0;
    sigwait(&stop, &signal);
  } else {
    window->show();
    QApplication::exec();
  }
  simulator.stop();
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--headless"});
  if (args.help() || !args.value("--config") || !args.value("--world")) {
    std::fprintf(stderr, "usage: simulator --config configs/app.yaml --world configs/simulator/worlds/stand.yaml [--name openarm] [--port 9000] [--bind 127.0.0.1] [--headless]\n");
    return args.help() ? 0 : 2;
  }
  try {
    return run(argc, argv, args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[simulator] %s\n", error.what());
    return 1;
  }
}
