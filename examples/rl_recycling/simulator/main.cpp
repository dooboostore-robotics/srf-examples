// 분리수거 월드 · 엔진을 창 없이 띄우고, 팔과 주행의 서버 자리를 넘겨받는다.
//   move_group 의 move_action → move_action_base, 그 자리에 RlPickNode · controller_server 의 follow_path → follow_path_base, 그 자리에 RlNavController
//   둘 다 꺼 두면 (기본) 엔진의 RPP · MoveIt 으로 달린다
#include <cstdlib>
#include <QGuiApplication>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "controllers/rl_nav_controller.hpp"
#include "engine.hpp"
#include "lds03_srf/simulator/hardware/simulated_lds_hardware.hpp"
#include "nodes/rl_pick/rl_pick_node.hpp"
#include "opencr_srf/simulator/hardware/simulated_opencr_hardware.hpp"
#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"
#include "robots/waffle_pi_arm.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/simulator.hpp"
#include "world/recycling_world.hpp"

namespace {

using srf_engine::Json;
using srf_engine::msgs::String;
using World = rl_recycling::sim::RecyclingWorld;

std::atomic<bool> g_stop{false};
void request_stop(int signal) {
  if (g_stop.exchange(true) && signal == SIGINT) std::_Exit(130);  // 두 번째 Ctrl+C: 끝나기를 기다리지 않는다
}

struct Truth {
  std::mutex mutex;
  std::string json;
  srf_engine::msgs::PoseStamped robot;
  std::atomic<double> next_time{0.0};
};

srf_engine::msgs::PoseWithCovarianceStamped start_pose(const srf_engine::Context& context, const srf_engine::msgs::Pose2D& start) {
  srf_engine::msgs::PoseWithCovarianceStamped pose;
  pose.header = srf_engine::msgs::Header{context.now(), "map"};
  pose.pose.pose.position = {start.x, start.y, 0.0};
  pose.pose.pose.orientation = srf_engine::math::from_yaw(start.theta);
  return pose;
}

void edit(World& world, const Json& r) {
  const std::string action = r["action"].as_string();
  const double x = r["x"].as_double(), y = r["y"].as_double();
  if (r["kind"].as_string("item") == "obstacle") {
    if (action == "remove") world.remove_obstacle(static_cast<int>(r["index"].as_int(-1)));
    else if (action == "add") world.add_obstacle(x, y, r["yaw"].as_double());
    else if (action == "move") world.move_obstacle(static_cast<int>(r["index"].as_int(-1)), x, y);
    return;
  }
  const int id = static_cast<int>(r["id"].as_int(0));
  if (action == "move") world.move_item(id, x, y);
  else if (action == "rotate") world.rotate_item(id, r["yaw"].as_double());
  else if (action == "tip") world.tip_item(id, r["lying"].as_bool(true));
  else if (action == "remove") world.remove_item(id);
  else if (action == "add") {
    if (const auto category = rl_recycling::sim::parse_category(r["category"].as_string("can"))) world.add_item(*category, x, y);
  }
}

}  // namespace

int main(int argc, char** argv) try {
  const srf_engine::Args args(argc, argv);
  if (args.help()) {
    std::cout << "usage: rl_recycling [--port 9700] [--seed N] [--items N] [--obstacles N] [--speed 1.0] [--duration SEC]\n"
                 "         [--params configs/rl_recycling.yaml] [--artifacts DIR] [--truth-period 0.5] [--relay]\n"
                 "         [--world FILE.yaml]   (시설 · 로봇과 그 자리. 기본: configs/simulator/worlds/recycling-facility.yaml)\n"
                 "  켜고 끄기: rl_pick/set_parameters enable · rl_controller_server/set_parameters FollowPath.enable\n";
    return 0;
  }
  const int port = args.get("--port", 9700);
  const std::uint32_t seed = args.get("--seed", std::uint32_t{42});
  rl_recycling::sim::SceneConfig scene;
  scene.seed = seed;
  scene.items = args.get("--items", scene.items);
  scene.obstacles = args.get("--obstacles", scene.obstacles);
  scene.rolling_resistance = args.get("--rolling-resistance", scene.rolling_resistance);
  const double target_speed = args.get("--speed", 1.0), duration = args.get("--duration", 0.0), truth_period = args.get("--truth-period", 0.5);
  const bool relay = args.flag("--relay");
  const std::string world_file = args.get("--world", std::string());  // 비면 configs/simulator/worlds/recycling-facility.yaml
  const auto params = srf_engine::yaml::load(args.get("--params", RL_RECYCLING_PARAMS));
  const std::string artifacts = args.get("--artifacts", RL_RECYCLING_ARTIFACTS_DIR);  // 엔진이 지도 · 일정을 여기에 쓴다 — 시험은 복사본으로
  for (const auto& list : {args.unknown(), args.positional()})
    if (!list.empty()) return std::cerr << "알 수 없는 인자: " << list.front() << " (--help)\n", 2;

  qputenv("QT_QPA_PLATFORM", "offscreen");  // 창 없이 (월드가 QImage 로 무늬를 만든다)
  QGuiApplication application(argc, argv);
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);

  srf_engine::Context::Options context_options;
  context_options.name = "rl_recycling";  // 원래 앱과 같은 이름: 파일 폴더 = <artifacts>/rl_recycling
  context_options.artifacts_directory = artifacts;
  context_options.executor_threads = 10;
  context_options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  const auto app_config = srf_engine::AppConfig::load(RL_RECYCLING_APP_CONFIG);
  context_options.packages = app_config.packages();
  context_options.network.host = "127.0.0.1";
  context_options.network.port = static_cast<std::uint16_t>(port);
  context_options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";
  app_config.add_network(context_options.network);
  context_options.network.relay.enabled = relay;  // object-detector 가 낸 토픽을 시험 프로그램도 받게 (rl_recycling_trial --watch)
  context_options.remappings = {{"move_action", "move_action_base", "move_group"}, {"follow_path", "follow_path_base", "controller_server"}};
  srf_engine::Context context(context_options);
  srf_engine::Node ui_node(context, "sim_ui");

  std::unique_ptr<World> world;
  rl_recycling::sim::WafflePiArm* robot = nullptr;  // 월드가 가진다
  try {
    world = std::make_unique<World>(world_file, RL_RECYCLING_APP_CONFIG);
    world->randomize(scene);
    robot = static_cast<rl_recycling::sim::WafflePiArm*>(world->add(std::make_unique<rl_recycling::sim::WafflePiArm>(world->robot_config(), true, seed)));
  } catch (const std::exception& error) {
    return std::cerr << "월드를 만들지 못했다: " << error.what() << "\n", 1;
  }
  robot->set_manual_arm(false);
  srf_simulator::Simulator simulator(context, *world, *robot);

  opencr_srf::simulator::SimulatedOpenCrOptions opencr_options;
  opencr_options.noisy = true;
  opencr_options.seed = seed;
  opencr_srf::simulator::SimulatedOpenCrHardware opencr(opencr_options);
  simulator.add_plugin(opencr);
  lds03_srf::simulator::SimulatedLdsOptions lds_options;
  lds_options.noisy = true;
  lds_options.seed = seed;
  lds_options.blocked_sectors = {{135.0, 204.0}};
  lds03_srf::simulator::SimulatedLdsHardware lds(lds_options);
  simulator.add_plugin(lds);
  realsense_srf::simulator::SimulatedRealSenseOptions camera_options;
  camera_options.model = realsense_srf::simulator::DepthModel::d435();
  camera_options.urdf_path = RL_RECYCLING_URDF_PATH;
  camera_options.hidden_links = {"end_effector_link"};
  camera_options.noisy = true;
  camera_options.seed = seed;
  camera_options.width = 640;
  camera_options.height = 360;
  camera_options.rate_hz = 1.0 / rl_recycling::sim::WafflePiArm::kCameraPeriod;
  realsense_srf::simulator::SimulatedRealSenseHardware camera(camera_options);
  simulator.add_plugin(camera);

  rl_recycling::EngineOptions options;
  options.urdf_path = RL_RECYCLING_URDF_PATH;
  const auto maps_dir = std::filesystem::path(context.artifacts_directory()) / "maps";
  options.maps_dir = maps_dir.string();
  options.gripper_mask = "detector/sim_realsense_gripper_ignore_mask.json";
  options.aim_offset = "offset/sim_vla_gripper_offset.json";
  options.detect_ignore_realsense = "detector/sim_realsense_ignore.json";
  options.map_state_file = (maps_dir / "map.json").string();
  options.map_restore = "map";
  options.srdf_path = RL_RECYCLING_SRDF_PATH;
  options.esdf = srf_engine::to_parameters(params["esdf"]);
  options.moveit_planner = srf_engine::to_parameters(params["moveit_planner"]);
  options.move_group = srf_engine::to_parameters(params["move_group"]);
  options.default_map = "recycling_facility";
  options.enable_moveit = options.enable_map = options.enable_arm = options.enable_status = options.enable_robot_state_publisher = options.enable_camera = true;
  options.wheel_radius = robot->robot().drive->wheel_radius;
  options.wheel_separation = robot->robot().drive->wheel_separation;
  options.scan_topic = "scan";
  options.scan_frame = "base_scan";
  options.scan_period = 0.1;
  options.imu_topic = "imu";
  options.imu_frame = "imu_link";
  options.imu_period = 0.02;
  options.control_read_period = 0.02;
  options.control_write_period = 0.02;
  options.control_period = 0.01;
  rl_recycling::Engine engine(context, opencr, &lds, options, &camera);
  if (const auto unused = context.unused_remappings(); !unused.empty()) {
    std::cerr << "[rl_recycling] 이름 바꾸기가 안 걸렸다: " << unused.front() << " — 서버 자리를 못 넘겨받는다\n";
    return 1;
  }

  if (params["rl_controller_server"]["FollowPath.enable"].as_bool(false) && !engine.uses_lidar()) {
    std::cerr << "[rl_recycling] 주행 정책을 켰는데 라이다가 없다 (RL_RECYCLING_SLAM_SENSORS 가 camera) — 정책은 scan 없이 못 달린다. lidar 나 lidar+camera 로 켠다\n";
    return 1;
  }

  // 팔: 한도는 엔진의 moveit_planner, 집기 값은 미션 정책의 것
  const auto mission = srf_engine::yaml::load(context.artifacts_directory() + "/configs/policy/mission/default.yaml");
  auto pick_params = srf_engine::to_parameters(params["rl_pick"]);
  pick_params["grip_open"] = mission["pick"]["grip_open"].as_double();
  pick_params["pre_grasp_m"] = mission["pick"]["pre_grasp_m"].as_double();
  for (const auto& [name, value] : context.parameters().declared("moveit_planner"))
    if (name == "lower_limits" || name == "upper_limits" || name == "min_tcp_z") pick_params[name] = value;
  rl_recycling::RlPickNode pick(context, "rl_pick", pick_params, RL_RECYCLING_URDF_PATH, RL_RECYCLING_SRDF_PATH);

  // 주행: costmap 은 엔진의 것을 같이 보고 (따로 두면 장애물 기억이 두 벌로 갈린다), RPP 파라미터도 원래 노드의 값 그대로
  auto controller_params = context.parameters().declared("controller_server");
  for (const auto& [name, value] : srf_engine::to_parameters(params["rl_controller_server"])) controller_params[name] = value;
  controller_params["FollowPath.plugin"] = std::string(rl_recycling::RlNavController::kType);
  srf_nav::ControllerRegistry registry = srf_nav::builtin_controllers();
  registry.add(rl_recycling::RlNavController::kType, [] { return std::make_unique<rl_recycling::RlNavController>(); });
  srf_nav::ControllerServerNode controller(context, engine.local_costmap(), "rl_controller_server", controller_params, registry);

  Truth truth;
  simulator.runner().add_listener([&truth, &context, robot, truth_period](srf_simulator::World& current) {
    std::string json;
    if (current.time() >= truth.next_time) {
      truth.next_time = current.time() + truth_period;
      json = static_cast<World&>(current).truth_json(context.now());
    }
    std::lock_guard<std::mutex> lock(truth.mutex);
    truth.robot.header = srf_engine::msgs::Header{context.now(), "map"};
    truth.robot.pose.position = {robot->pose.x, robot->pose.y, 0.0};
    truth.robot.pose.orientation = srf_engine::math::from_yaw(robot->pose.theta);
    if (!json.empty()) truth.json = std::move(json);
  });
  ui_node.create_service<String, String>("recycling/reset", [&](const String& request) {
    const Json r = Json::parse(request.data).value_or(Json::object());
    const bool home = r["robot_home"].as_bool(false);
    auto start = world->layout().robot_start;
    if (const auto& at = r["robot"]; at.is_array() && at.as_array().size() == 3) start = {at.as_array()[0].as_double(), at.as_array()[1].as_double(), at.as_array()[2].as_double()};
    simulator.runner().post([r, home, start, &truth, robot](srf_simulator::World& current) {
      auto& recycling = static_cast<World&>(current);
      auto config = recycling.scene();
      if (r["seed"].is_number()) config.seed = static_cast<std::uint32_t>(r["seed"].as_int());
      config.items = static_cast<int>(r["items"].as_int(config.items));
      config.obstacles = static_cast<int>(r["obstacles"].as_int(config.obstacles));
      recycling.randomize(config);
      auto* physics = recycling.physics();
      if (const int id = home && physics != nullptr ? physics->body(robot->body) : -1; id >= 0) {
        auto pose = physics->body_pose(id);
        pose.x = start.x;
        pose.y = start.y;
        pose.q = {std::cos(start.theta / 2.0), 0.0, 0.0, std::sin(start.theta / 2.0)};
        physics->place(robot->body, pose);
      }
      truth.next_time = 0.0;
    });
    if (home) ui_node.publish("initialpose", start_pose(context, start));
    return String{R"({"ok":true})"};
  });
  ui_node.create_service<String, String>("sim/edit", [&](const String& request) {
    simulator.runner().post([r = Json::parse(request.data).value_or(Json::object()), &truth](srf_simulator::World& current) {
      edit(static_cast<World&>(current), r);
      truth.next_time = 0.0;
    });
    return String{R"({"ok":true})"};
  });

  simulator.start();
  simulator.runner().set_speed(target_speed);
  if (!engine.start()) {
    std::cerr << "[rl_recycling] 로봇 시작 실패\n";
    simulator.stop();
    return 1;
  }
  std::printf("[rl_recycling] 실행 port=%d seed=%u\n", port, seed);
  std::fflush(stdout);

  using Clock = std::chrono::steady_clock;
  const auto began = Clock::now();
  auto last_governor = began, last_truth = began, last_status = began;
  std::uint64_t last_missed = engine.sensor_missed() + engine.control_missed();
  double speed = target_speed, last_stamp = 0.0;
  bool placed = false;
  while (!g_stop.load() && (duration <= 0.0 || Clock::now() - began < std::chrono::duration<double>(duration))) {
    engine.log_status();
    const auto now = Clock::now();
    if (!placed && now - began >= std::chrono::seconds(3)) {  // 지도를 불러온 뒤 출발 자리를 알린다
      placed = true;
      ui_node.publish("initialpose", start_pose(context, world->layout().robot_start));
    }
    if (now - last_governor >= std::chrono::milliseconds(500)) {  // 센서 · 제어가 주기를 놓치면 배속을 낮춘다 (원래 앱과 같은 규칙)
      last_governor = now;
      const std::uint64_t missed = engine.sensor_missed() + engine.control_missed(), delta = missed - last_missed;
      last_missed = missed;
      const double lag = engine.slam_lag();
      if (delta > 4 || lag > 0.5) speed = std::max(0.125, std::min(speed, target_speed) * 0.85);
      else if (delta == 0 && lag < 0.2) speed = std::min(target_speed, std::max(speed, 0.125) * 1.15);
      if (std::abs(speed - simulator.runner().speed()) > 1e-3) simulator.runner().set_speed(speed);
    }
    srf_engine::msgs::PoseStamped pose;
    std::string json;
    {
      std::lock_guard<std::mutex> lock(truth.mutex);
      pose = truth.robot;
      if (now - last_truth >= std::chrono::duration<double>(truth_period / 2.0)) json = truth.json, last_truth = now;
    }
    if (pose.header.stamp > last_stamp) last_stamp = pose.header.stamp, ui_node.publish("recycling/truth_pose", pose);
    if (!json.empty()) ui_node.publish("recycling/truth", String{std::move(json)});
    if (now - last_status >= std::chrono::seconds(10)) {
      last_status = now;
      std::printf("[rl_recycling] t=%.1f 배속 %.2f\n", context.now(), simulator.runner().speed());
      std::fflush(stdout);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  engine.stop();
  simulator.stop();
  context.shutdown();
  return 0;
} catch (const std::exception& error) {
  std::cerr << "[rl_recycling] " << error.what() << "\n";
  return 1;
}
