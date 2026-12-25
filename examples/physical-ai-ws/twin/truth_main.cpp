// 실물 역할 (truth): 물리값이 보통 값에서 어긋난 시뮬 로봇 하나. 밖에서는 실물 로봇 (physical_ai_robot) 과 같은 App 으로 보인다.
//   physical_ai_truth --seed N --answers DIR --motion arm|base|curve|pick|approach --record FILE.mcap    동작 하나를 창 없이 가장 빨리
//   physical_ai_truth --seed N --answers DIR --live [--motion NAME]    실시간 + 창 (키보드로 바퀴, 슬라이더로 팔). --headless 면 창 없이
//   어긋난 값과 참 자세는 --answers 폴더에만 쓴다. 채점 (physical_ai_twin_score) 만 읽는다. 값을 뽑는 함수는 이 파일에만 있다 (맞추는 프로그램에 링크되지 않는다)
#include <QApplication>
#include <QDockWidget>
#include <QFormLayout>
#include <QSlider>
#include <QTimer>

#include <pthread.h>
#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <exception>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "motion.hpp"
#include "scene.hpp"
#include "simulation.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/random.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_twin/mirror/window.hpp"
#include "srf_twin/track.hpp"
#include "trial.hpp"

namespace {
using namespace physical_ai;
using sim::RobotPhysics;

RobotPhysics draw(std::uint32_t seed) {
  srf_engine::Random random(seed * 7919U + 17U);
  RobotPhysics out;
  for (std::size_t i = 0; i < sim::kPhysicsCount; ++i) out[i] += random.uniform(-1.7, 1.7) * sim::kPhysics[i].spread;  // 고르게 (표준편차가 폭과 같다)
  out[sim::kCommandDelay] = std::round(out[sim::kCommandDelay] * 100.0) / 100.0;  // OpenCR 루프 10 ms
  return out;
}

// 사람의 손이 리더로 집기를 할 때 팔로워가 받은 명령 (1 단계의 시뮬, 물리값은 보통 로봇)
srf_twin::Commands picked_by_hand(const std::string& motion, const std::string& scratch) {
  sim::SimulationOptions options;
  options.record = scratch;
  const auto trial = sim::run_pick(twin::kPickSeed, motion == "pick" ? sim::Pick::Arm : sim::Pick::Look, options);
  if (!trial.error.empty()) throw std::runtime_error("집기 동작: " + trial.error);
  auto commands = sim::read_recording(scratch).commands;
  std::filesystem::remove(scratch);
  return commands;
}

// 팔 슬라이더: arm_joint_command 를 낸다 (실물 로봇의 App 에도 그대로 듣는 토픽). 만지지 않으면 아무것도 내지 않고 잰 각을 따라 움직인다
class ArmPanel final : public QWidget {
 public:
  explicit ArmPanel(srf_engine::Node& node) : publisher_(node.create_publisher<srf_engine::msgs::JointState>("arm_joint_command", srf_engine::QOS_COMMAND)) {
    auto* form = new QFormLayout(this);
    for (std::size_t i = 0; i < 5; ++i) {
      sliders_[i] = new QSlider(Qt::Horizontal, this);
      sliders_[i]->setRange(static_cast<int>(kLow[i] * 1e4), static_cast<int>(kHigh[i] * 1e4));
      form->addRow(i < 4 ? QString("관절 %1").arg(i + 1) : QString("그리퍼"), sliders_[i]);
      connect(sliders_[i], &QSlider::actionTriggered, this, [this] { moving_ = true; });  // 끌기 · 눌러 건너뛰기 · 키 (setValue 는 아니다)
    }
    subscription_ = node.subscribe<srf_engine::msgs::JointState>("joint_states", [this](const srf_engine::msgs::JointState& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      const char* names[] = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
      for (std::size_t i = 0; i < 5; ++i) measured_[i] = srf_twin::value_of(m, names[i], m.position);
    });
    auto* timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this] { tick(); });
    timer->start(20);
  }
  ~ArmPanel() override { subscription_.cancel(); }

 private:
  static constexpr sim::Joints kLow{-2.8, -1.7, -1.5, -1.7, -0.010}, kHigh{2.8, 1.5, 1.4, 1.9, 0.019};
  void tick() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!moving_) {
      command_ = measured_;
      for (std::size_t i = 0; i < 5; ++i) sliders_[i]->setValue(static_cast<int>(measured_[i] * 1e4));
      return;
    }
    bool left = false;
    for (std::size_t i = 0; i < 5; ++i) {  // 1 rad/s 로 다가간다
      const double target = sliders_[i]->value() * 1e-4, step = (i < 4 ? 1.0 : 0.05) * 0.02;
      command_[i] += std::clamp(target - command_[i], -step, step);
      left = left || std::abs(target - command_[i]) > 1e-4 || sliders_[i]->isSliderDown();
    }
    publisher_.publish(sim::arm_command(command_));
    moving_ = left;
  }

  srf_engine::Publisher<srf_engine::msgs::JointState> publisher_;
  srf_engine::Subscription<srf_engine::msgs::JointState> subscription_;
  std::array<QSlider*, 5> sliders_{};
  std::mutex mutex_;
  sim::Joints measured_{}, command_{};
  bool moving_ = false;
};

struct Live {
  std::string place, screenshot;
  double duration = 0.0;
  bool headless = false;
};

// 실시간: 사람이 몬다 (창의 키보드 · 슬라이더, 웹 텔레옵). 동작을 주면 5 초 뒤에 한 번 튼다
int run_live(int argc, char** argv, sim::SimulationOptions options, const std::optional<srf_twin::Commands>& commands, const Live& live) {
  sigset_t stop;
  sigemptyset(&stop), sigaddset(&stop, SIGINT), sigaddset(&stop, SIGTERM);
  std::unique_ptr<QApplication> application;
  if (live.headless) {
    pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // 스레드를 만들기 전에
  } else {
    if (!live.screenshot.empty()) qputenv("SRF_SIM_VIEW", "cpu");  // 시뮬레이터 (simulator/main.cpp) 와 같다: 그림으로 저장할 때는 CPU 렌더러
    application = std::make_unique<QApplication>(argc, argv);
  }
  sim::Simulation simulation(options);
  std::optional<sim::Player> player;
  if (commands) {
    auto later = *commands;
    const auto shift = [](auto& track) { for (auto& item : track) item.first += 5.0; };
    shift(later.arm), shift(later.base), shift(later.torque);
    player.emplace(std::move(later), simulation.follower().app->context());
  }
  srf_simulator::SharedScene scene;
  bool placed = false;
  simulation.simulator().runner().add_listener([&](srf_simulator::World& world) {
    if (!placed && world.time() > 0.5) placed = true, simulation.world().place_objects(options.object);
    if (player) player->play(world.time());
    if (live.headless) return;
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (wall < scene.next_wall) return;
    scene.next_wall = wall + 1.0 / 60.0;
    std::vector<srf_simulator::render::Instance> instances;
    simulation.world().add_render_instances(instances, true);
    std::lock_guard<std::mutex> lock(scene.mutex);
    scene.instances = std::move(instances);
  });
  simulation.simulator().start();
  std::printf("[truth] 진짜 역할 :%d\n", options.port + 1);
  std::fflush(stdout);
  if (live.headless) {
    const timespec limit{static_cast<time_t>(live.duration), 0};
    sigtimedwait(&stop, nullptr, live.duration > 0.0 ? &limit : nullptr);
  } else {
    srf_engine::Node node(simulation.follower().app->context(), "sim_ui");
    srf_simulator::SceneWindow window(scene, simulation.simulator().snapshots(), node, "cmd_vel_teleop", nullptr,
                                      [&simulation](double speed) { simulation.simulator().runner().set_speed(speed); }, 1.0);
    window.setWindowTitle("진짜 (truth) — W A S D 로 몰고, 슬라이더로 팔");
    window.setAttribute(Qt::WA_ShowWithoutActivating);
    window.set_simulation(&simulation.simulator().host());
    auto* dock = new QDockWidget("팔", &window);
    dock->setWidget(new ArmPanel(node));
    window.addDockWidget(Qt::BottomDockWidgetArea, dock);
    srf_twin::place_window(window, live.place);
    window.show();
    if (live.duration > 0.0)
      QTimer::singleShot(static_cast<int>(live.duration * 1000), &window, [&] {
        if (!live.screenshot.empty()) window.grab().save(QString::fromStdString(live.screenshot));
        QApplication::quit();
      });
    application->exec();
    simulation.simulator().stop();  // 창 (ArmPanel) 이 사라지기 전에: 도는 콜백이 그 멤버를 만진다
  }
  simulation.simulator().stop();
  return 0;
}

int run(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--unmodeled", "--typical", "--live", "--headless", "--no-camera"});
  const auto seed = static_cast<std::uint32_t>(args.get("--seed", 0));
  const std::string answers = args.get("--answers", ""), name = args.get("--motion", ""), record = args.get("--record", "");
  const bool typical = args.flag("--typical"), unmodeled = args.flag("--unmodeled"), live = args.flag("--live");
  const Live view{args.get("--place", ""), args.get("--screenshot", ""), args.get("--duration", 0.0), args.flag("--headless")};
  const std::string scene_name = args.get("--scene", "approach"), config = args.get("--config", ""), bind = args.get("--bind", "127.0.0.1");
  const bool camera = !args.flag("--no-camera");
  const int port = args.get("--port", 9310);
  if (args.help() || answers.empty() || (!live && (name.empty() || record.empty())) || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: physical_ai_truth --seed N --answers DIR --motion arm|base|curve|pick|approach --record FILE.mcap [--unmodeled] [--typical]\n"
                         "  --unmodeled: 복제가 모르는 효과 (백래시 · 데워지는 모터 · 바닥 이음매) 를 더한다.  --typical: 어긋남 없이 보통 값\n"
                         "       physical_ai_truth --seed N --answers DIR --live [--scene approach|curve] [--motion NAME] [--record FILE.mcap] [--port 9310] [--bind ADDRESS] [--config app.yaml]\n"
                         "         [--place left|right] [--no-camera] [--headless] [--duration SEC] [--screenshot PATH]    실시간. 창에서 몬다\n"
                         "  --bind: 기본 127.0.0.1 (이 PC 만). 다른 기기에 열려면 0.0.0.0. app.yaml 에 network.security: true 가 없으면 누구나 붙는다 (있으면 network.clients 의 App 만)\n");
    return args.help() ? 0 : 2;
  }
  std::filesystem::create_directories(answers);
  const RobotPhysics physics = typical ? RobotPhysics() : draw(seed);
  if (const std::string hidden = answers + "/physics.yaml"; !std::filesystem::exists(hidden)) {
    physics.save(hidden, "숨긴 물리값 — 채점만 읽는다");
  } else {
    const auto kept = RobotPhysics::load(hidden);
    for (std::size_t i = 0; i < sim::kPhysicsCount; ++i)  // 파일은 숫자를 줄여 적는다
      if (std::abs(kept[i] - physics[i]) > 1e-9) throw std::runtime_error(hidden + " 는 다른 진짜 (씨 · 보통 값) 의 답이다: 덮어쓰면 그 폴더의 참 자세와 짝이 깨진다. --answers 를 다른 폴더로");
  }

  auto options = twin::scene(live && name.empty() ? scene_name : name);
  options.seed = seed;
  options.follower_name = "truth";
  options.follower_physics = physics;
  options.room = true;
  options.status_period = 0.05;  // 실기 펌웨어
  options.record = record;
  if (unmodeled) options.unmodeled = {0.25 * sim::kDeg, 0.10, 60.0}, options.seams = true;
  std::optional<srf_twin::Commands> played;
  if (!name.empty()) played = name == "pick" || name == "approach" ? picked_by_hand(name, answers + "/hand_" + name + "_" + std::to_string(std::time(nullptr)) + "_" + std::to_string(::getpid()) + ".mcap") : sim::motion(name);
  if (live) {
    options.network = true, options.wrist_camera = camera;
    options.port = port - 1;  // Simulation 은 팔로워를 +1 에 연다
    if (!config.empty()) options.follower = RobotConfig::load(config);
    options.follower.open_to(bind);
    return run_live(argc, argv, options, played, view);
  }
  const auto& commands = *played;

  sim::Simulation simulation(options);
  auto& robot = simulation.follower();
  sim::Player player(commands, robot.app->context());
  std::FILE* poses = std::fopen((answers + "/poses_" + name + ".csv").c_str(), "w");
  if (poses == nullptr) throw std::runtime_error(answers + " 에 쓰지 못한다");
  std::fprintf(poses, "time,x,y,yaw,tcp_x,tcp_y,tcp_z\n");
  const double end = commands.end() + 1.5;
  bool placed = false;
  while (simulation.time() < end) {
    if (!placed && simulation.time() > 0.5) placed = true, simulation.world().place_objects(options.object);
    player.play(simulation.time());
    simulation.step();
    const auto tcp = robot.body->tcp_world();
    std::fprintf(poses, "%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", simulation.time(), robot.body->pose.x, robot.body->pose.y, robot.body->pose.theta, tcp[0], tcp[1], tcp[2]);
  }
  std::fclose(poses);
  if (options.desk) std::printf("[truth] %s: 물체를 %s\n", name.c_str(), simulation.world().target()->held ? "쥐고 있다" : "못 쥐었다");
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[truth] %s\n", error.what());
    return 1;
  }
}
