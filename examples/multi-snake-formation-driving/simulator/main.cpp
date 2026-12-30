// The lab with its robots, in a window or without one (--headless)
#include <pthread.h>
#include <signal.h>

#include <QApplication>
#include <cstdio>
#include <cstdlib>
#include <exception>

#include "simulation.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/net/keys.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/scene_view.hpp"

namespace {
int run(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config") || !args.value("--world")) {
    std::printf("usage: snake_formation_simulator --config APP.yaml --world WORLD.yaml [--server HOST:PORT] [--port 9000] [--artifacts DIR] [--security on|off] [--speed 1] [--no-noise] [--headless]\n"
                "  --world      the room and its robots. Every robot is an App of its own, with the name it has there\n"
                "  --server     the control room the robots connect to\n"
                "  --port       of the first robot, the next ones count up\n"
                "  --artifacts  the robots keep their files in DIR/<name>\n"
                "  In the window: Ctrl+drag moves a chair or a desk\n");
    return args.help() ? 0 : 2;
  }
  snake_formation::SimulationOptions options;
  options.world = *args.value("--world");
  options.artifacts = args.get("--artifacts", std::string("artifacts"));
  options.server = args.get("--server", std::string());
  options.port = static_cast<std::uint16_t>(args.get("--port", 9000));
  options.speed = args.get("--speed", 1.0);
  options.noisy = !args.flag("--no-noise");
  const auto config = srf_engine::AppConfig::load(*args.value("--config"));
  const auto security = srf_engine::net::security_argument(args);

  if (args.flag("--headless")) {
    sigset_t stop_signals;
    sigemptyset(&stop_signals);
    sigaddset(&stop_signals, SIGINT);
    sigaddset(&stop_signals, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);  // before any thread starts: sigwait takes them
    snake_formation::Simulation simulation(options, config, security);
    simulation.start();
    int signal = 0;
    sigwait(&stop_signals, &signal);
    pthread_sigmask(SIG_UNBLOCK, &stop_signals, nullptr);  // the second Ctrl+C does not wait
    return 0;
  }
  QApplication application(argc, argv);
  snake_formation::Simulation simulation(options, config, security);
  simulation.start();
  auto& simulator = simulation.simulator();
  srf_simulator::SceneWindow window(simulation.scene(), simulator.snapshots(), simulation.node(), "cmd_vel_teleop", nullptr, [&simulator](double speed) { simulator.runner().set_speed(speed); }, options.speed);
  window.setWindowTitle("multi-snake-formation-driving simulator");
  window.setAttribute(Qt::WA_ShowWithoutActivating);  // what is being typed in the terminal stays there
  window.set_simulation(&simulator.host());
  window.resize(1500, 900);
  window.show();
  return QApplication::exec();
}
}  // namespace

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[simulator] %s\n", error.what());
    return 1;
  }
}
