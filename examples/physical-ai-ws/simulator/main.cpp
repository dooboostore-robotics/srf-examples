// 시뮬레이터: 월드 하나에 leader · follower (로봇마다 App 하나 — 실기 두 대처럼). 진실 화면 창이 뜬다 (--headless 면 창 없이).
//   --hand 를 주면 가짜 손이 리더를 잡고 집기 한 번을 한다. 안 주면 서비스로 직접 해 본다 (README)
#include <QApplication>
#include <QComboBox>
#include <QTimer>

#include <pthread.h>
#include <signal.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "operator.hpp"
#include "realsense_simulator_panel.hpp"
#include "simulation.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "stop_signals.hpp"
#include "trial.hpp"

#ifndef PHYSICAL_AI_ARTIFACTS_DIR  // CMake 가 이 ws 의 절대 경로로 넣는다
#define PHYSICAL_AI_ARTIFACTS_DIR "artifacts"
#endif

using namespace physical_ai;

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--headless", "--no-noise", "--no-camera", "--desk-camera"});
  if (args.help()) {
    std::printf("usage: physical_ai_simulator [--hand arm|approach] [--seed 1] [--record FILE.mcap] [--world FILE.yaml] [--port 9000] [--bind ADDRESS] [--artifacts DIR]\n"
                "         [--no-camera] [--desk-camera] [--no-noise] [--speed 1] [--headless] [--duration SEC] [--screenshot PATH]\n"
                "  --hand arm: 리더를 책상 앞에 두고 팔만 · approach: 0.5 m 뒤에서 밀고 와서 집기. 끝난 뒤에도 계속 돈다 (Ctrl-C)\n"
                "  --world: 월드 파일 (물건 · 두 로봇과 그 자리). 기본 configs/simulator/worlds/desk.yaml\n"
                "  --port: leader, follower 는 +1.  --artifacts: 로봇마다 그 아래 <이름>/configs/app.yaml\n"
                "  --bind: 기본 127.0.0.1 (이 PC 만). 다른 기기에 열려면 0.0.0.0. 두 app.yaml 에 network.security: true 가 없으면 누구나 붙는다 (있으면 network.clients 의 App 만)\n"
                "  --no-camera: 두 로봇의 손목 D435 를 끈다.  --desk-camera: 책상 옆에 세운 카메라도 켠다 (desk_camera/…)\n"
                "  --record: 팔로워 App 의 토픽 (리더 관절 · 팔로워 관절 · 명령 · 카메라 · tf · odom) 을 MCAP 한 파일에\n");
    return 0;
  }
  const std::string artifacts = args.get("--artifacts", std::string(PHYSICAL_AI_ARTIFACTS_DIR)), hand = args.get("--hand", ""), bind = args.get("--bind", "127.0.0.1");
  if (!hand.empty() && hand != "arm" && hand != "approach") {
    std::fprintf(stderr, "--hand 는 arm|approach\n");
    return 2;
  }
  const bool headless = args.flag("--headless");
  const double speed = args.get("--speed", 1.0), duration = args.get("--duration", 0.0);
  const auto screenshot = args.value("--screenshot");
  sim::SimulationOptions options;
  options.network = true;
  options.port = args.get("--port", 9000);
  options.wrist_camera = !args.flag("--no-camera"), options.desk_camera = args.flag("--desk-camera");
  options.noisy = !args.flag("--no-noise");
  options.record = args.get("--record", "");
  options.world = args.get("--world", "");
  const auto seed = static_cast<std::uint32_t>(args.get("--seed", 1));
  if (!args.unknown().empty()) {
    std::fprintf(stderr, "모르는 인자: %s\n", args.unknown().front().c_str());
    return 2;
  }
  try {
    options.leader = RobotConfig::load(artifacts + "/leader/configs/app.yaml");
    options.follower = RobotConfig::load(artifacts + "/follower/configs/app.yaml");
    options.leader.open_to(bind), options.follower.open_to(bind);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[physical_ai_sim] 설정: %s\n", error.what());
    return 1;
  }

  std::unique_ptr<QApplication> application;
  sigset_t stop_signals;
  sigemptyset(&stop_signals);
  sigaddset(&stop_signals, SIGINT);
  sigaddset(&stop_signals, SIGTERM);
  if (headless) {
    pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);  // 스레드를 만들기 전에 막아 둔다: Ctrl-C · kill 은 아래에서 받는다
  } else {
    if (screenshot) qputenv("SRF_SIM_VIEW", "cpu");  // 창을 그림으로 저장할 때는 CPU 렌더러 (GPU 프레임버퍼는 grab 이 못 읽는다)
    application = std::make_unique<QApplication>(argc, argv);
  }

  auto setup = sim::setup_pick(seed, hand == "approach" ? sim::Pick::Look : sim::Pick::Arm, options);
  if (hand.empty()) setup.options.leader_start.reset(), setup.options.follower_start.reset();  // 대본이 없으면 월드 파일의 자리
  std::unique_ptr<sim::Simulation> owner;
  try {
    owner = std::make_unique<sim::Simulation>(setup.options);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[physical_ai_sim] %s\n", error.what());
    return 1;
  }
  sim::Simulation& simulation = *owner;
  std::unique_ptr<sim::Operator> person;
  srf_simulator::SharedScene scene;
  bool placed = false;
  // 시뮬레이션 스레드 (100 Hz): 물체 놓기 → 가짜 손 → 화면에 넘길 장면 (실시간 60 Hz)
  simulation.simulator().runner().add_listener([&](srf_simulator::World& world) {
    if (!placed && world.time() > 0.5) placed = true, simulation.world().place_objects(setup.target);
    if (!hand.empty() && !person && world.time() > 2.0) {
      std::function<std::vector<sim::KeyFrame>()> look;
      if (setup.look) look = [&] { return setup.look(simulation); };
      person = std::make_unique<sim::Operator>(simulation, setup.script, true, setup.push, std::move(look));
    }
    if (person) {
      const bool was = person->done();
      person->step();
      if (!was && person->done()) {
        const auto* target = simulation.world().target();
        std::printf("[physical_ai_sim] 손 동작 끝 — %s\n", !person->error().empty() ? person->error().c_str() : target->held ? "물체를 들고 있다" : "물체를 놓쳤다");
        std::fflush(stdout);
      }
    }
    if (headless) return;
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (wall < scene.next_wall) return;
    scene.next_wall = wall + 1.0 / 60.0;
    std::vector<srf_simulator::render::Instance> instances;
    simulation.world().add_render_instances(instances, true);
    const auto label = [](const sim::Simulation::Robot& robot, const char* name) { return srf_simulator::SharedScene::Label{{robot.body->pose.x, robot.body->pose.y, 0.5}, name}; };
    std::lock_guard<std::mutex> lock(scene.mutex);
    scene.instances = std::move(instances);
    scene.labels = {label(simulation.leader(), "leader"), label(simulation.follower(), "follower")};
  });
  simulation.simulator().runner().set_speed(speed);
  simulation.simulator().start();
  std::printf("[physical_ai_sim] leader :%d · follower :%d%s\n", options.port, options.port + 1, options.record.empty() ? "" : (" · 녹화 " + options.record).c_str());
  std::fflush(stdout);

  if (headless) {
    int signal = 0;
    if (duration > 0.0) {
      (void)sim::stop_asked(stop_signals, duration);
    } else {
      sigwait(&stop_signals, &signal);
      sigdelset(&stop_signals, SIGTERM);
      if (options.record.empty()) pthread_sigmask(SIG_UNBLOCK, &stop_signals, nullptr);  // 두 번째 Ctrl+C 는 끝나기를 기다리지 않는다
    }
  } else {
    srf_engine::Node keyboard(simulation.follower().app->context(), "sim_ui");
    std::optional<realsense_srf::simulator::RealSenseSimulatorUiPlugin> panel;  // 창보다 먼저 만든다: 창이 사라질 때 탭을 부른다
    srf_simulator::SceneWindow window(scene, simulation.simulator().snapshots(), keyboard, "cmd_vel_teleop", nullptr,
                                      [&simulation](double next) { simulation.simulator().runner().set_speed(next); }, speed);
    window.setWindowTitle("physical-ai simulator — leader · follower");
    window.setAttribute(Qt::WA_ShowWithoutActivating);
    window.set_simulation(&simulation.simulator().host());
    if (auto* chooser = window.findChild<QComboBox*>()) chooser->setCurrentIndex(1);  // 로봇 고르기 메뉴: 팔로워를 본다
    if (auto* camera = simulation.follower().camera.get()) window.add_plugin(panel.emplace(camera));
    window.resize(1500, 900);
    window.show();
    if (duration > 0.0) {
      QTimer::singleShot(static_cast<int>(duration * 1000), &window, [&window, screenshot] {
        if (screenshot) window.grab().save(QString::fromStdString(*screenshot));
        QApplication::quit();
      });
    }
    application->exec();
  }
  simulation.simulator().stop();
  person.reset();
  return 0;
}
