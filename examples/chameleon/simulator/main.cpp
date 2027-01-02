// The app in the simulator: the same engine with simulated boards. A window shows the truth (walk with W A S D), --headless runs without it. --limp: it waits for the service "stand", as the real one
#include <QApplication>

#include <pthread.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "engine/app.hpp"
#include "engine/engine.hpp"
#include "opencr_srf/simulator/simulated_buzzer.hpp"
#include "lds03_srf/simulator/hardware/simulated_lds_hardware.hpp"
#include "realsense_simulator_panel.hpp"
#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"
#include "simulator/chameleon_body.hpp"
#include "simulator/hardware/simulated_leg_board.hpp"
#include "simulator/world/chameleon_world.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/simulator.hpp"

namespace {
int run(int argc, char** argv, const srf_engine::Args& args) {
  const auto config = srf_engine::AppConfig::load(args.get("--config", ""));
  const std::string world_file = args.get("--world", "");
  const int port = args.get("--port", 9000);
  const bool headless = args.flag("--headless"), noisy = !args.flag("--no-noise"), limp = args.flag("--limp");

  sigset_t stop;
  sigemptyset(&stop), sigaddset(&stop, SIGINT), sigaddset(&stop, SIGTERM);
  if (headless) pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // before any thread: sigwait below takes them
  std::unique_ptr<QApplication> application;
  if (!headless) application = std::make_unique<QApplication>(argc, argv);

  // Declared in this order because they go in the opposite one: world, app and devices, simulator
  const auto world_config = srf_simulator::WorldConfig::load(world_file, srf_simulator::with_simulator_package(config.paths()));
  if (world_config.robots.size() != 1 || !world_config.robots.front().legs) throw std::runtime_error(world_file + ": robots must hold one body with legs");
  const auto& robot = world_config.robots.front();
  chameleon::ChameleonWorld world(world_config, [noisy](const srf_simulator::RobotConfig& config) {
    return std::make_unique<chameleon::ChameleonBody>(config, noisy, 42U);
  });
  auto& body = dynamic_cast<srf_simulator::robots::ArmRobot&>(*world.find(robot.name));

  body.set_manual_arm(false);  // the boards command the joints, not the panel of the simulator

  auto app_options = chameleon::app_options(config, args.get("--name", robot.name), args.get("--bind", "127.0.0.1"), port);
  app_options.artifacts_directory = args.get("--artifacts", "artifacts");
  app_options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::App app(nullptr, app_options);
  chameleon::EngineOptions options;
  options.robot_description = chameleon::read_urdf(config);
  options.stand_at_start = !limp;  // it is put on the floor standing

  std::array<opencr_srf::simulator::SimulatedBuzzer, 2> buzzers;  // the speaker of this computer
  chameleon::SimulatedLegBoard left("left", {"FL", "RL"}, [&](int hertz, int milliseconds) { buzzers[0].play(hertz, milliseconds); });
  chameleon::SimulatedLegBoard right("right", {"FR", "RR"}, [&](int hertz, int milliseconds) { buzzers[1].play(hertz, milliseconds); }, &left);
  lds03_srf::simulator::SimulatedLdsOptions lds;
  lds.noisy = false;  // the body (ArmRobot) already adds the noise of IMU and lidar
  lds03_srf::simulator::SimulatedLdsHardware lidar(lds);
  options.maps_directory = app.context().artifacts_directory() + "/maps";
  options.policy_folder = chameleon::policy_folder(config, args.get("--config", ""));

  realsense_srf::simulator::SimulatedRealSenseOptions see;
  see.urdf_text = options.robot_description, see.urdf_dir = *srf_engine::resolve_package_uri(config.packages(), "package://chameleon_description/urdf");
  see.noisy = noisy;
  for (const std::string leg : {"FL", "FR", "RL", "RR"}) see.hidden_links.push_back(leg + "_end_effector_link");  // a red mark of the URDF, not a part
  realsense_srf::simulator::SimulatedRealSenseHardware camera(see);

  srf_simulator::Simulator simulator(world);
  auto& slot = simulator.add_robot(body, app);
  simulator.add_plugin(left, slot), simulator.add_plugin(right, slot), simulator.add_plugin(lidar, slot), simulator.add_plugin(camera, slot);
  chameleon::Engine engine(app.context(), left, right, lidar, &camera, options);
  srf_engine::Node ui(app.context(), "sim_ui");
  srf_simulator::SharedScene scene;
  world.draw(body, std::make_shared<srf_simulator::render::RobotMesh>(options.robot_description, see.urdf_dir));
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
    realsense_srf::simulator::RealSenseSimulatorUiPlugin picture(&camera);  // before the window: it goes after it
    srf_simulator::SceneWindow window(scene, simulator.snapshots(), ui, "cmd_vel_teleop", nullptr, [&](double speed) { simulator.runner().set_speed(speed); }, 1.0);
    window.setWindowTitle(QStringLiteral("chameleon simulator"));
    window.set_simulation(&simulator.host());
    window.add_plugin(picture);
    window.resize(1200, 800);
    window.show();
    QApplication::exec();
  }
  engine.stop();
  camera.stop();
  simulator.stop();
  app.shutdown();
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--headless", "--no-noise", "--limp"});
  if (args.help() || !args.value("--config") || !args.value("--world")) {
    std::fprintf(stderr, "usage: chameleon_simulator --config configs/app.yaml --world configs/simulator/worlds/room.yaml [--name NAME] [--port 9000] [--bind 127.0.0.1] [--artifacts artifacts] [--no-noise] [--limp] [--headless]\n");
    return args.help() ? 0 : 2;
  }
  try {
    return run(argc, argv, args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[simulator] %s\n", error.what());
    return 1;
  }
}
