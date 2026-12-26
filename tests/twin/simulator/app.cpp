// 시뮬 로봇 app 의 몸통: 실기와 같은 Engine 에 대역 장치를 넣는다. 진실 화면 창 (W A S D 로 몬다), --headless 면 창 없이
//   sim/truth (JSON) 는 확인용 진실값이다: twin-meter 는 듣지 않는다
#include "simulator/app.hpp"

#include <QApplication>
#include <QTimer>

#include <pthread.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "engine/engine.hpp"
#include "engine/robot_app.hpp"
#include "lds03_srf/sim/simulated_lds.hpp"
#include "opencr_srf/sim/simulated_opencr.hpp"
#include "realsense_sim_panel.hpp"
#include "realsense_srf/sim/simulated_realsense.hpp"
#include "simulator/hands.hpp"
#include "simulator/world/measured.hpp"
#include "simulator/world/twin_world.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/simulator.hpp"

namespace twin_test {
namespace render = srf_simulator::render;

namespace {
constexpr const char* kLens = "camera_rgb_optical_frame";
}

std::optional<std::string> run_simulator(int argc, char** argv, const srf_engine::Args& args) {
  const auto config = srf_engine::AppConfig::load(args.get("--config", ""));
  const int port = args.get("--port", 9000);
  const bool headless = args.flag("--headless"), noisy = !args.flag("--no-noise");
  const double speed = args.get("--speed", 1.0);

  // 잰 것을 연다: 이름 (날짜_시각) 이나 last (가장 나중 것)
  const fs::path measurements = args.get("--measurements", "");
  const auto worlds = measured_worlds(measurements);
  std::string measured = args.get("--measured", "");
  if (measured == "last") measured = worlds.empty() ? throw std::runtime_error(measurements.string() + ": 잰 세상이 없다. twin-meter 에서 \"시뮬 세상으로 만들기\" 를 누른다") : worlds.front();
  const std::string world_file = measured.empty() ? args.get("--world", "") : (measurements / measured / "world" / "world.yaml").string();
  const auto body_known = measured.empty() ? std::nullopt : MeasuredBody::load(measurements / measured);

  sigset_t stop;
  sigemptyset(&stop), sigaddset(&stop, SIGINT), sigaddset(&stop, SIGTERM);
  if (headless) pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // 스레드를 만들기 전에: 아래 sigwait 가 받는다
  std::unique_ptr<QApplication> application;
  if (!headless) application = std::make_unique<QApplication>(argc, argv);

  // 선언 차례 = 수명: 월드 > App · 장치 > 시뮬레이터
  const auto packages = srf_simulator::with_simulator_package(config.packages());
  auto world_config = srf_simulator::WorldConfig::load(world_file, packages);
  if (world_config.robots.size() != 1 || !world_config.robots.front().drive) throw std::runtime_error(world_file + ": robots 에 바퀴 로봇이 하나 있어야 한다");
  auto& robot_config = world_config.robots.front();
  std::string urdf = twin_test::read_robot_urdf(config);
  auto camera_model = realsense_srf::sim::DepthModel::d435();
  if (body_known) {
    const auto body_object = std::find_if(world_config.objects.begin(), world_config.objects.end(), [&](const auto& one) { return one.name == robot_config.object; });
    const auto file = fs::absolute(fs::path(args.get("--artifacts", "artifacts")) / "measured_robot.urdf");
    fs::create_directories(file.parent_path());
    body_known->write(urdf, robot_config, kLens, file.string());
    body_known->see(camera_model);
    urdf = read_file(file.string());
    body_object->urdf = file.string(), body_object->pose = body_known->start();
    robot_config.drive->wheel_radius = body_known->wheel_radius(), robot_config.drive->wheel_separation = body_known->wheel_separation();
    robot_config.drive->motor.max_speed = body_known->wheel_speed(), robot_config.physics.command_delay = body_known->command_delay();
    std::printf("[simulator] 잰 몸: 바퀴 %.1f mm · 바퀴 사이 %.0f mm · 가장 빠른 속도 %.2f m/s · 늦음 %.0f ms\n", 1e3 * body_known->wheel_radius(), 1e3 * body_known->wheel_separation(), body_known->wheel_speed() * body_known->wheel_radius(), 1e3 * body_known->command_delay());
  } else if (!measured.empty()) std::printf("[simulator] %s 에는 잰 몸이 없다: 세상만 불러온다\n", measured.c_str());
  twin_test::TwinWorld world(world_config, [noisy](const srf_simulator::ObjectConfig& body, const srf_simulator::RobotConfig& robot) { return std::make_unique<srf_simulator::robots::WheeledRobot>(body, robot, noisy, 42U); });
  auto& body = dynamic_cast<srf_simulator::robots::WheeledRobot&>(*world.find(robot_config.object));

  auto app_options = twin_test::robot_app(config, args.get("--name", robot_config.name), args.get("--bind", "127.0.0.1"), port);
  app_options.artifacts_directory = args.get("--artifacts", "artifacts");
  app_options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::App app(nullptr, app_options);
  twin_test::EngineOptions options;
  options.robot_description = urdf;
  options.maps_directory = app.context().artifacts_directory() + "/maps";
  options.wheel_radius = robot_config.drive->wheel_radius, options.wheel_separation = robot_config.drive->wheel_separation;

  // 바퀴 · IMU · 라이다의 잡음은 몸 (WheeledRobot) 이 낸다: 장치에서 두 번 넣지 않는다
  opencr_srf::sim::SimulatedOpenCr opencr(opencr_srf::sim::SimulatedOpenCrOptions{false, 42U, {}});
  lds03_srf::sim::SimulatedLdsOptions lds;
  lds.noisy = false;
  lds03_srf::sim::SimulatedLds lidar(lds);
  realsense_srf::sim::SimulatedRealSenseOptions camera_options;
  camera_options.model = camera_model;
  camera_options.serial = robot_config.name;
  camera_options.urdf_text = options.robot_description;
  camera_options.urdf_dir = *srf_engine::resolve_package_uri(packages, "package://multi_control_description/urdf");
  camera_options.color_link = camera_options.depth_link = kLens;
  camera_options.noisy = noisy;
  realsense_srf::sim::SimulatedRealSense camera(camera_options);
  world.draw(body, std::make_shared<render::RobotMesh>(options.robot_description, camera_options.urdf_dir));

  srf_simulator::Simulator simulator(world);
  auto& slot = simulator.add_robot(body, app);
  simulator.add_plugin(opencr, slot), simulator.add_plugin(lidar, slot), simulator.add_plugin(camera, slot);
  twin_test::Engine engine(app.context(), opencr, lidar, &camera, options);
  srf_engine::Node ui(app.context(), "sim_ui");
  srf_simulator::SharedScene scene;
  std::optional<std::string> next;
  Hands hands(simulator.runner(), scene, world, body, kLens, worlds, measured, [&next](const std::string& name) { next = name, QApplication::quit(); });
  int step = 0;
  simulator.runner().add_listener([&](srf_simulator::World&) {  // 시뮬레이션 스레드, 100 Hz
    hands.step(world);
    if (++step % 10 == 0) {
      char text[160];
      std::snprintf(text, sizeof(text), R"({"robot":{"x":%.4f,"y":%.4f,"z":%.4f,"yaw":%.5f}})", body.pose.x, body.pose.y, body.z, body.pose.theta);
      ui.publish("sim/truth", srf_engine::msgs::String{text});
    }
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (headless || wall < scene.next_wall) return;
    scene.next_wall = wall + 1.0 / 60.0;
    std::vector<render::Instance> instances;
    world.add_render_instances(instances, true);
    hands.draw(instances);
    std::lock_guard<std::mutex> lock(scene.mutex);
    scene.instances = std::move(instances);
  });
  simulator.start();
  simulator.runner().set_speed(speed);
  engine.start();
  std::printf("[simulator] %s :%d · %s\n", app_options.name.c_str(), port, world_file.c_str());
  std::fflush(stdout);

  if (headless) {
    int signal = 0;
    sigwait(&stop, &signal);
  } else {
    realsense_srf::sim::RealSenseSimUiPlugin panel(&camera);  // 창보다 먼저 만든다: 창이 사라질 때 탭을 부른다
    srf_simulator::SceneWindow window(scene, simulator.snapshots(), ui, "cmd_vel_teleop", nullptr, [&](double next) { simulator.runner().set_speed(next); }, speed);
    window.setWindowTitle(measured.empty() ? QStringLiteral("simulator — 진짜 노릇을 하는 로봇") : QStringLiteral("simulator — twin 이 잰 세상 %1").arg(QString::fromStdString(measured)));
    window.setAttribute(Qt::WA_ShowWithoutActivating);
    window.set_simulation(&simulator.host());
    window.add_plugin(panel);
    window.add_plugin(hands);
    window.resize(1200, 800);
    window.show();
    QApplication::exec();
  }
  engine.stop();
  camera.stop();
  simulator.stop();
  app.shutdown();
  return next;
}

}  // namespace twin_test
