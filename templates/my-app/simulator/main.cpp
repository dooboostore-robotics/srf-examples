// The app in the simulator: the same engine with simulated devices. A window shows the truth (drive with W A S D), --headless runs without it
#include <QApplication>

#include <pthread.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "engine/app.hpp"
#include "engine/engine.hpp"
#include "lds03_srf/simulator/hardware/simulated_lds_hardware.hpp"
#include "opencr_srf/simulator/hardware/simulated_opencr_hardware.hpp"
#include "simulator/world/app_world.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/simulator.hpp"

namespace {
int run(int argc, char** argv, const srf_engine::Args& args) {
  const auto config = srf_engine::AppConfig::load(args.get("--config", ""));
  const std::string world_file = args.get("--world", "");
  const int port = args.get("--port", 9000);
  const bool headless = args.flag("--headless"), noisy = !args.flag("--no-noise");

  sigset_t stop;
  sigemptyset(&stop), sigaddset(&stop, SIGINT), sigaddset(&stop, SIGTERM);
  if (headless) pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // before any thread: sigwait below takes them
  std::unique_ptr<QApplication> application;
  if (!headless) application = std::make_unique<QApplication>(argc, argv);

  // Declared in this order because they go in the opposite one: world, app and devices, simulator
  const auto world_config = srf_simulator::WorldConfig::load(world_file, srf_simulator::with_simulator_package(config.paths()));
  if (world_config.robots.size() != 1 || !world_config.robots.front().drive) throw std::runtime_error(world_file + ": robots must hold one robot with wheels");
  const auto& robot = world_config.robots.front();
  my_app::AppWorld world(world_config, [noisy](const srf_simulator::RobotConfig& config) {
    return std::make_unique<srf_simulator::robots::WheeledRobot>(config, noisy, 42U);
  });
  auto& body = dynamic_cast<srf_simulator::robots::WheeledRobot&>(*world.find(robot.name));

  auto app_options = my_app::app_options(config, args.get("--name", robot.name), args.get("--bind", "127.0.0.1"), port);
  app_options.artifacts_directory = args.get("--artifacts", "artifacts");
  app_options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::App app(nullptr, app_options);
  my_app::EngineOptions options;
  options.robot_description = my_app::read_urdf(config);
  options.wheel_radius = robot.drive->wheel_radius, options.wheel_separation = robot.drive->wheel_separation;
  options.maps_directory = app.context().artifacts_directory() + "/maps";

  // The body (WheeledRobot) already adds the noise of wheels, IMU and lidar: not a second time in the devices
  opencr_srf::simulator::SimulatedOpenCrHardware opencr(opencr_srf::simulator::SimulatedOpenCrOptions{false, 42U, {}});
  lds03_srf::simulator::SimulatedLdsOptions lds;
  lds.noisy = false;
  lds03_srf::simulator::SimulatedLdsHardware lidar(lds);

  srf_simulator::Simulator simulator(world);
  auto& slot = simulator.add_robot(body, app);
  simulator.add_plugin(opencr, slot), simulator.add_plugin(lidar, slot);
  my_app::Engine engine(app.context(), opencr, lidar, options);
  srf_engine::Node ui(app.context(), "sim_ui");
  srf_simulator::SharedScene scene;
  world.draw(body, std::make_shared<srf_simulator::render::RobotMesh>(options.robot_description, *srf_engine::resolve_package_uri(config.packages(), "package://my_app_description/urdf")));
  simulator.runner().add_listener([&](srf_simulator::World&) {  // simulation thread: hands the window a picture 60 times a second
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (headless || wall < scene.next_wall) return;
    scene.next_wall = wall + 1.0 / 60.0;
    std::vector<srf_simulator::render::Instance> instances;
    world.add_render_instances(instances, true);
    const std::lock_guard<std::mutex> lock(scene.mutex);
    scene.instances = std::move(instances);
  });
  simulator.start();
  engine.start();
  std::printf("[simulator] %s :%d %s\n", app_options.name.c_str(), port, world_file.c_str());
  std::fflush(stdout);

  if (headless) {
    int signal = 0;
    sigwait(&stop, &signal);
  } else {
    srf_simulator::SceneWindow window(scene, simulator.snapshots(), ui, "cmd_vel_teleop", nullptr, [&](double speed) { simulator.runner().set_speed(speed); }, 1.0);
    window.setWindowTitle(QStringLiteral("my_app simulator"));
    window.set_simulation(&simulator.host());
    window.resize(1200, 800);
    window.show();
    QApplication::exec();
  }
  engine.stop();
  simulator.stop();
  app.shutdown();
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--headless", "--no-noise"});
  if (args.help() || !args.value("--config") || !args.value("--world")) {
    std::fprintf(stderr, "usage: my_app_simulator --config configs/app.yaml --world configs/simulator/worlds/room.yaml [--name NAME] [--port 9000] [--bind 127.0.0.1] [--artifacts artifacts] [--no-noise] [--headless]\n");
    return args.help() ? 0 : 2;
  }
  try {
    return run(argc, argv, args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[simulator] %s\n", error.what());
    return 1;
  }
}
