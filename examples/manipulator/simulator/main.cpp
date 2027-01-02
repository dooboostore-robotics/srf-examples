// 시뮬레이터 app: 실기와 같은 Engine 에 시뮬 장치를 넣는다. 진실 화면 창 (오른쪽 탭: 팔 조종 · 손목 카메라), --headless 면 창 없이
#include <QApplication>

#include <pthread.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "realsense_simulator_panel.hpp"
#include "simulator/panels/arm_panel.hpp"
#include "simulator/simulation.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"

namespace {
int run(int argc, char** argv, const srf_engine::Args& args) {
  const bool headless = args.flag("--headless");
  sigset_t stop;
  sigemptyset(&stop), sigaddset(&stop, SIGINT), sigaddset(&stop, SIGTERM);
  if (headless) pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // 스레드를 만들기 전에: 아래 sigwait 가 받는다
  std::unique_ptr<QApplication> application;
  if (!headless) application = std::make_unique<QApplication>(argc, argv);

  manipulator::sim::SimulationOptions options;
  options.config = args.get("--config", ""), options.world = args.get("--world", ""), options.artifacts = args.get("--artifacts", "artifacts");
  options.name = args.get("--name", ""), options.host = args.get("--bind", "127.0.0.1"), options.port = args.get("--port", 9000);
  options.noisy = !args.flag("--no-noise"), options.camera = !args.flag("--no-camera");
  if (const int seed = args.get("--seed", -1); seed >= 0) options.world_seed = static_cast<std::uint32_t>(seed);
  if (const auto physics = args.get("--physics", ""); !physics.empty()) options.physics = srf_simulator::PhysicsConfig::load(physics, {});
  manipulator::sim::Simulation simulation(options);
  auto& runner = simulation.simulator().runner();
  srf_simulator::SharedScene scene;
  srf_engine::Node ui(simulation.app().context(), "sim_ui");
  int step = 0;
  runner.add_listener([&](srf_simulator::World&) {  // 시뮬레이션 스레드, 100 Hz
    if (++step % 10 == 0)
      for (const auto& touch : simulation.take_touched()) ui.publish("sim/touched", srf_engine::msgs::String{touch});  // 확인용 참값
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (headless || wall < scene.next_wall) return;
    scene.next_wall = wall + 1.0 / 60.0;
    std::vector<srf_simulator::render::Instance> instances;
    simulation.world().add_render_instances(instances, true);
    const std::lock_guard<std::mutex> lock(scene.mutex);
    scene.instances = std::move(instances);
  });
  simulation.start();
  std::printf("[simulator] :%d %s\n", options.port, options.world.c_str());
  std::fflush(stdout);

  if (headless) {
    int signal = 0;
    sigwait(&stop, &signal);
  } else {
    realsense_srf::simulator::RealSenseSimulatorUiPlugin camera_tab(simulation.camera());  // 창보다 먼저 만든다: 창이 사라질 때 탭을 부른다
    manipulator::sim::ArmPanelPlugin arm_tab(simulation.arm());
    srf_simulator::SceneWindow window(scene, simulation.simulator().snapshots(), ui, "cmd_vel_teleop", nullptr, [&](double speed) { runner.set_speed(speed); }, 1.0);
    window.setWindowTitle(QStringLiteral("manipulator simulator"));
    window.setAttribute(Qt::WA_ShowWithoutActivating);
    window.set_simulation(&simulation.simulator().host());
    window.add_plugin(arm_tab);
    if (simulation.camera() != nullptr) window.add_plugin(camera_tab);
    window.resize(1200, 800);
    window.show();
    QApplication::exec();
  }
  simulation.simulator().stop();  // 위의 listener 가 scene · ui 를 만진다
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--headless", "--no-noise", "--no-camera"});
  if (args.help() || !args.value("--config")) {
    std::fprintf(stderr, "usage: simulator --config configs/app.yaml [--world configs/simulator/worlds/bench.yaml] [--physics FILE] [--seed N] [--name NAME] [--port 9000] [--bind 127.0.0.1] [--artifacts artifacts] [--no-noise] [--no-camera] [--headless]\n");
    return args.help() ? 0 : 2;
  }
  try {
    return run(argc, argv, args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[simulator] %s\n", error.what());
    return 1;
  }
}
