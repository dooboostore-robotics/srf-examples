#include <QApplication>
#include <QTimer>

#include <algorithm>
#include <array>
#include <filesystem>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "srf_engine/util/args.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/util/env.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/math.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/simulator.hpp"
#include "srf_simulator/snapshot.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_engine/time/simulated_time_source.hpp"

#include "panels/arm_panel.hpp"
#include "engine.hpp"
#include "robots/waffle_pi_arm.hpp"
#include "lds03_srf/simulator/hardware/simulated_lds_hardware.hpp"
#include "opencr_srf/simulator/simulated_buzzer.hpp"
#include "opencr_srf/simulator/hardware/simulated_opencr_hardware.hpp"
#include "realsense_simulator_panel.hpp"
#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"

#ifndef SRF_DEFAULT_WS_URDF_PATH
#define SRF_DEFAULT_WS_URDF_PATH "configs/robots/default_ws_description/urdf/turtlebot3_manipulation.urdf"
#endif
#ifndef SRF_DEFAULT_WS_ARTIFACTS_DIR
#define SRF_DEFAULT_WS_ARTIFACTS_DIR "artifacts"
#endif

namespace {

std::atomic<bool> g_stop{false};
void request_stop(int) { g_stop.store(true); }

// 상판 빈 자리. 시뮬레이션 스레드(listener)가 갱신하고 서비스는 이 값만 읽는다.
struct DeckFreeSpot {
  std::atomic<bool> valid{false};
  std::atomic<double> x{0.05};
  std::atomic<double> y{0.0};
};

// 고정물(LDS/팔 베이스)과 이미 올려둔 물건을 피해 상판 위 빈 자리를 고른다.
// D435는 상판보다 낮아서 상판 공간을 차지하지 않는다. 로봇은 상판을 볼 수 없으므로
// 카메라 대신 월드의 물건 자리로 계산한다.
std::optional<std::pair<double, double>> find_deck_free(
    const srf_simulator::World& world,
    const srf_default_ws::sim::WafflePiArm& robot) {
  constexpr double kPuckRadius = 0.02;
  constexpr double kDeckHeight = 0.08;    // 밑면이 이보다 높으면 상판에 올린 (또는 든) 물건이다
  constexpr double kMargin = 0.015;
  constexpr double kMinArmReach = 0.09;   // 팔 베이스에서 너무 가까우면 IK 불가
  constexpr double kMaxArmReach = 0.32;
  constexpr double kLdsRadius = 0.034;    // LDS 박스 반대각
  const double robot_x = robot.pose.x;
  const double robot_y = robot.pose.y;
  const double robot_yaw = robot.pose.theta;
  const double c = std::cos(robot_yaw);
  const double s = std::sin(robot_yaw);
  const std::array<double, 11> xs{0.05, 0.04, 0.03, 0.02, 0.01, 0.0,
                                  -0.01, -0.02, -0.03, -0.04, -0.05};
  const std::array<double, 7> ys{0.0, 0.04, -0.04, 0.08, -0.08, 0.10, -0.10};
  for (double bx : xs) {
    for (double by : ys) {
      const double arm_distance = std::hypot(bx + 0.092, by);
      if (arm_distance < kMinArmReach + kPuckRadius + kMargin ||
          arm_distance > kMaxArmReach) {
        continue;
      }
      if (std::hypot(bx + 0.024, by) < kLdsRadius + kPuckRadius + kMargin) {
        continue;
      }
      bool free = true;
      for (const auto& object : world.objects()) {
        if (!object || object->is_static || object->z < kDeckHeight) {
          continue;
        }
        const double dx = object->pose.x - robot_x;
        const double dy = object->pose.y - robot_y;
        const double local_x = c * dx + s * dy;
        const double local_y = -s * dx + c * dy;
        if (std::hypot(bx - local_x, by - local_y) <
            object->radius + kPuckRadius + kMargin) {
          free = false;
          break;
        }
      }
      if (free) {
        return std::make_pair(bx, by);
      }
    }
  }
  return std::nullopt;
}

}  // namespace

int main(int argc, char** argv) {
  QApplication application(argc, argv);

  const srf_engine::Args args(argc, argv);
  if (args.help()) {
    std::cout << "usage: srf_default_ws_simulator [--port 9000] [--duration SEC] [--world FILE.yaml] [--pucks 0-10]\n"
                 "                          [--seed N] [--no-noise] [--slam] [--arm] [--config APP_YAML]\n"
                 "  --world: 월드 파일 (물건 · 로봇과 그 자리). 기본 configs/simulator/worlds/maze.yaml. --pucks · --seed 를 주면 파일의 값 대신 쓴다\n";
    return 0;
  }
  int port = 9000;
  double duration = 0.0;
  std::optional<int> pucks;  // 월드 파일의 puck_1 … 중 앞에서 몇 개. 안 주면 파일대로
  std::string world_file = std::string(SRF_DEFAULT_WS_CONFIGS_DIR) + "/simulator/worlds/maze.yaml";
  std::uint32_t seed = 42;
  bool noisy = true;
  bool slam = false;
  std::string config = std::string(SRF_DEFAULT_WS_CONFIGS_DIR) + "/app.yaml";  // App 설정 (app.yaml) — network: 보안 · 열쇠 · 받는 App 의 목록, packages: 월드 파일의 package://
  bool arm = true;  // srf_default_ws 로봇은 매니퓰레이터/MoveIt 포함이 기본
  try {
    port = args.get("--port", port);
    duration = args.get("--duration", duration);
    if (args.value("--pucks")) pucks = args.get("--pucks", 0);
    world_file = args.get("--world", world_file);
    seed = args.get("--seed", seed);
    noisy = !args.flag("--no-noise");
    slam = args.flag("--slam");
    arm = args.flag("--arm") || arm;
    config = args.get("--config", config);
  } catch (const std::invalid_argument& error) {
    std::cerr << error.what() << "\n";
    return 2;
  }
  for (const auto& list : {args.unknown(), args.positional()}) {
    if (!list.empty()) {
      std::cerr << "알 수 없는 인자: " << list.front() << " (--help)\n";
      return 2;
    }
  }

  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);

  srf_engine::Context::Options context_options;
  // App 이름 = 실기 엔진과 같은 로봇 이름 (시뮬 로봇도 그 로봇) — 파일 폴더 = artifacts/srf_default_ws/ (maps · models)
  context_options.name = "srf_default_ws";
  context_options.artifacts_directory = srf_engine::env::get("SRF_DEFAULT_WS_ARTIFACTS_DIR", SRF_DEFAULT_WS_ARTIFACTS_DIR);
  context_options.executor_threads = 10;
  context_options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  if (port > 0) {
    context_options.network.name = context_options.name;
    context_options.network.host = "0.0.0.0";
    context_options.network.port = static_cast<std::uint16_t>(port);
    context_options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";
  }
  std::unique_ptr<srf_engine::Context> context_holder;
  std::unique_ptr<srf_simulator::World> world;
  srf_default_ws::sim::WafflePiArm* robot_model = nullptr;  // 월드가 가진다
  try {
    const auto app_config = srf_engine::AppConfig::load(config);
    context_options.packages = app_config.packages();  // package:// (cartographer 의 자기 몸 거르기)
    if (port > 0) app_config.add_network(context_options.network);
    auto world_config = srf_simulator::WorldConfig::load(world_file, srf_simulator::with_simulator_package(app_config.paths()));
    if (world_config.robots.size() != 1) throw std::runtime_error(world_file + ": robots 에 로봇이 하나 있어야 한다");
    if (args.value("--seed")) world_config.seed = srf_simulator::Seed{seed};
    if (pucks) std::erase_if(world_config.objects, [&](const auto& object) { return object.name.starts_with("puck_") && std::atoi(object.name.c_str() + 5) > *pucks; });
    world = std::make_unique<srf_simulator::World>(world_config, [&](const srf_simulator::RobotConfig& config) {
      auto robot = std::make_unique<srf_default_ws::sim::WafflePiArm>(config, noisy, seed);
      robot_model = robot.get();
      return robot;
    });
    context_holder = std::make_unique<srf_engine::Context>(context_options);
  } catch (const std::exception& error) {
    std::cerr << "[srf_default_ws_sim] 시작 실패: " << error.what() << "\n";
    return 1;
  }
  srf_engine::Context& context = *context_holder;
  srf_engine::Node ui_node(context, "sim_ui");

  // MoveIt이 기본 제어자다. 패널에서 슬라이더를 움직이면 수동으로 전환된다.
  robot_model->set_manual_arm(!arm);

  srf_simulator::Simulator simulator(context, *world, *robot_model);

  // 하드웨어 시뮬: 각 하드웨어 레포의 시뮬 장치 (srf-simulator 플러그인 — 로봇 장착 자리에 붙고, 엔진에는 실기와 같은 장치 인터페이스)
  opencr_srf::simulator::SimulatedBuzzer buzzer;
  opencr_srf::simulator::SimulatedOpenCrHardware opencr({noisy, seed, [&buzzer](int hz, int ms) { buzzer.play(hz, ms); }});
  lds03_srf::simulator::SimulatedLdsOptions lds_options;
  lds_options.noisy = noisy;
  lds_options.seed = seed;
  lds03_srf::simulator::SimulatedLdsHardware lds(lds_options);
  realsense_srf::simulator::SimulatedRealSenseOptions camera_options;
  camera_options.model = realsense_srf::simulator::DepthModel::d435();
  camera_options.urdf_path = SRF_DEFAULT_WS_URDF_PATH;
  camera_options.noisy = noisy;
  camera_options.seed = seed;
  camera_options.width = 160;  // 예전 2.5D 스텁과 같은 크기 (엔진 · 학습이 쓰는 값)
  camera_options.height = 120;
  realsense_srf::simulator::SimulatedRealSenseHardware camera(camera_options);
  simulator.add_plugin(opencr);
  simulator.add_plugin(lds);
  simulator.add_plugin(camera);

  srf_default_ws::EngineOptions options;
  options.urdf_path = SRF_DEFAULT_WS_URDF_PATH;
  options.maps_dir = (std::filesystem::path(context.artifacts_directory()) / "maps").string();
  options.enable_moveit = true;
  // 맵 목록/로드/저장은 SLAM 여부와 무관하게 항상 쓸 수 있어야 한다.
  options.enable_map = true;
  options.slam = slam;
  options.enable_rl = true;
  options.enable_arm = true;
  options.enable_status = true;
  options.enable_robot_state_publisher = true;
  options.enable_camera = true;
  options.wheel_radius = robot_model->robot().drive->wheel_radius;
  options.wheel_separation = robot_model->robot().drive->wheel_separation;
  options.scan_topic = "scan";
  options.scan_frame = "base_scan";
  options.scan_period = 0.1;
  options.imu_topic = "imu";
  options.imu_frame = "imu_link";
  options.imu_period = 0.02;
  options.control_read_period = 0.02;
  options.control_write_period = 0.02;
  options.control_period = 0.01;

  srf_default_ws::Engine engine(context, opencr, &lds, options, &camera);
  // 상판 빈 자리는 시뮬레이션 스레드에서 매 스텝 계산해 두고, 서비스는 캐시만 읽는다.
  // (서비스 핸들러가 world.objects()를 직접 읽으면 시뮬레이션 스레드와 경쟁한다.)
  DeckFreeSpot deck_free;
  simulator.runner().add_listener(
      [&deck_free, robot_model](srf_simulator::World& current) {
        const auto spot = find_deck_free(current, *robot_model);
        if (spot) {
          deck_free.x.store(spot->first);
          deck_free.y.store(spot->second);
          deck_free.valid.store(true);
        } else {
          deck_free.valid.store(false);
        }
      });
  ui_node.create_service<srf_engine::msgs::String, srf_engine::msgs::String>(
      "sim/deck_free", [&deck_free](const srf_engine::msgs::String&) {
        if (!deck_free.valid.load()) {
          return srf_engine::msgs::String{
              R"({"ok":false,"error":"상판에 빈 자리가 없다"})"};
        }
        char buffer[128];
        std::snprintf(buffer, sizeof(buffer),
                      "{\"ok\":true,\"x\":%.4f,\"y\":%.4f,\"yaw\":0}",
                      deck_free.x.load(), deck_free.y.load());
        return srf_engine::msgs::String{buffer};
      });
  // 진실 화면 (srf-simulator SceneWindow): 미로 월드 기본 장면 + 로봇 URDF 메시. 장면은 시뮬레이션 스레드가 실시간 60 Hz 로 복사해 둔다
  srf_simulator::SharedScene shared_scene;
  simulator.runner().add_listener([&shared_scene, &camera, robot_model](srf_simulator::World& current) {
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (wall < shared_scene.next_wall) return;
    shared_scene.next_wall = wall + 1.0 / 60.0;
    std::vector<srf_simulator::render::Instance> instances;
    srf_simulator::render::add_basic_world_instances(current, instances);
    camera.robot_mesh().add_instances(*robot_model, robot_model->joint_positions(), instances);
    std::lock_guard<std::mutex> lock(shared_scene.mutex);
    shared_scene.instances = std::move(instances);
  });
  // Ctrl+끌기: 퍽을 집어 옮기고 (Ctrl+Shift 들기 · Ctrl+Alt 돌리기). 인스턴스 id = world.objects() 순번 + 1. 월드는 시뮬레이션 스레드만 만진다
  const auto move_object = [&simulator](int id, std::optional<double> x, std::optional<double> y, std::optional<double> z, std::optional<double> yaw) {
    simulator.runner().post([=](srf_simulator::World& current) {
      auto& objects = current.objects();
      const auto index = static_cast<std::size_t>(id - 1);
      if (id < 1 || index >= objects.size()) return;
      auto& object = objects[index];
      if (!object || object->held || object->is_static) return;
      object->move_to(srf_engine::msgs::Pose2D{x.value_or(object->pose.x), y.value_or(object->pose.y), yaw.value_or(object->pose.theta)},
                      std::clamp(z.value_or(object->z), 0.0, 1.0));
    });
  };
  shared_scene.edits.move = [move_object](int id, double x, double y) { move_object(id, x, y, std::nullopt, std::nullopt); };
  shared_scene.edits.lift = [move_object](int id, double z, bool) { move_object(id, std::nullopt, std::nullopt, z, std::nullopt); };
  shared_scene.edits.rotate = [move_object](int id, double yaw) { move_object(id, std::nullopt, std::nullopt, std::nullopt, yaw); };
  realsense_srf::simulator::RealSenseSimulatorUiPlugin camera_tab(&camera);  // 오른쪽 탭: 손목 D435. 창보다 먼저 만든다: 창이 사라질 때 탭을 부른다
  srf_default_ws::sim::ArmPanelPlugin arm_tab(*robot_model);    // 오른쪽 탭: 팔 조종
  srf_simulator::SceneWindow window(shared_scene, simulator.snapshots(), ui_node, "cmd_vel_teleop");
  window.setWindowTitle("srf default sim (truth)");
  window.set_simulation(&simulator.host());
  window.add_plugin(camera_tab);
  window.add_plugin(arm_tab);
  window.show();
  window.raise();
  window.activateWindow();
  window.view().setFocus();
  simulator.start();
  if (!engine.start()) {
    std::cerr << "[srf_default_ws_sim] 로봇 시작 실패\n";
    simulator.stop();
    return 1;
  }

  std::printf("[srf_default_ws_sim] noise: body[%s] opencr[%s] lds[%s] camera[%s]\n",
              robot_model->noise_summary().c_str(), opencr.noise_summary().c_str(),
              lds.noise_summary().c_str(), camera.noise_summary().c_str());
  std::printf("[srf_default_ws_sim] world: %s seed=%u port=%d\n", world_file.c_str(), seed, port);
  std::printf("[srf_default_ws_sim] 실행. Ctrl+C로 정지한다.\n");
  std::fflush(stdout);

  const auto start_time = std::chrono::steady_clock::now();
  auto last_sim_status = std::chrono::steady_clock::now();
  auto last_objects = last_sim_status;
  while (!g_stop.load()) {
    application.processEvents();
    engine.log_status();
    const auto now = std::chrono::steady_clock::now();
    if (now - last_objects >= std::chrono::milliseconds(250)) {
      last_objects = now;
      srf_engine::msgs::Path path;
      path.header = srf_engine::msgs::Header{context.now(), "odom"};
      if (const auto* object = world->find("puck_3")  /* 노란 퍽 */; object != nullptr) {
        srf_engine::msgs::PoseStamped pose;
        pose.header = path.header;
        pose.pose.position = {object->pose.x, object->pose.y,
                              object->z + object->height / 2.0};
        pose.pose.orientation = srf_engine::math::from_yaw(object->pose.theta);
        path.poses.push_back(pose);
      }
      ui_node.publish<srf_engine::msgs::Path>("sim_graspable", std::move(path));
    }
    if (now - last_sim_status >= std::chrono::seconds(2)) {
      last_sim_status = now;
      if (auto snapshot = simulator.snapshots().latest()) {
        std::printf("[srf_default_ws_sim] pose=%.2f,%.2f,%.1f° cmd=%.2f,%.2f\n",
                    snapshot->robot_pose.x, snapshot->robot_pose.y,
                    snapshot->robot_pose.theta * 180.0 / 3.141592653589793,
                    snapshot->command.linear.x, snapshot->command.angular.z);
        std::fflush(stdout);
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (duration > 0.0 &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count() >=
            duration) {
      break;
    }
  }

  std::printf("[srf_default_ws_sim] 정지 중...\n");
  std::fflush(stdout);
  engine.stop();
  simulator.stop();
  window.close();
  context.shutdown();
  std::printf("[srf_default_ws_sim] 종료\n");
  return 0;
}
