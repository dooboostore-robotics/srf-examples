// multi-control ws 의 시뮬레이터: 월드 하나에 로봇 여러 대 (진실 화면 창이 뜬다, --headless 면 창 없이).
//   로봇 하나 = App 하나 (실기 플릿처럼 — 앱 이름 = 로봇 이름, 포트도 따로). viz 는 앱 이름으로 로봇을 가린다 (net::app_named).
//   srf-simulator 가 로봇 ↔ App 을 묶는다 (Simulator::add_robot): 모든 App 이 한 시뮬레이션 시계를 따르고, 로봇끼리 부딪히고 서로의 센서에 보인다.
//   world/      월드 = 월드 파일 (configs/worlds: srf-simulator 의 brick-room · town · arena + 로봇들) → MultiControlWorld (물리 + 렌더 장면 = 물체 + 열기구 + 로봇들)
//   robots/     로봇마다 파일 하나 (robots/robot.hpp 의 SimRobot — 몸 · 하드웨어 시뮬 장치 · engine 설정 · 화면 탭):
//                 turtlebot (기본)       TurtleBot3: 2D 라이다 (scan) + 카메라. cartographer 는 scan + points
//                 turtlebot-camera       TurtleBot3 에서 2D 라이다를 뺀 것: 카메라만. cartographer 는 points 만 (collision_monitor 없음)
//                 turtlebot-manipulator  TurtleBot3 + 팔: 2D 라이다 + 손목 카메라 (팔을 움직이면 카메라가 따라간다)
//                 drone                  드론: 카메라만. cartographer 는 points 만
//                 drone-lidar            드론: 3D 라이다 (lidar/points) + 카메라. cartographer 는 라이다 클라우드를 points 입력으로 받는다
//   하드웨어 시뮬: 각 하드웨어 레포의 sim/ (opencr-srf · lds03-srf · realsense-srf) 이 로봇의 장착 자리에 붙고, engine 에 실기와 같은 장치로 들어간다.
//               hardwares/lidar3d 는 드라이버 레포가 없어 클라우드를 바로 낸다
//   진실 화면: srf-simulator SceneWindow — 위쪽 메뉴에서 로봇을 고르면 따라가기 · WASD 가 그 로봇으로. 오른쪽 탭 = 로봇마다의 카메라 · 팔
//   토픽 (로봇마다 자기 App 에서): cmd_vel_teleop (Viz 텔레옵 · 창의 키보드 → twist_mux → cmd_vel) · sim/truth (진실 자세 JSON — sim_check 가 본다)
#include <QApplication>
#include <QTimer>

#include <pthread.h>
#include <signal.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <filesystem>
#include <thread>
#include <utility>
#include <vector>

#include "android_srf/sim/simulated_sensor_server.hpp"
#include "engine/robot_name.hpp"
#include "hardwares/lidar3d/simulator_lidar3d.hpp"
#include "iphone_srf/sim/simulated_sensor_stream.hpp"
#include "picam_srf/sim/simulated_picam.hpp"
#include "realsense_sim_panel.hpp"
#include "realsense_srf/sim/simulated_realsense.hpp"
#include "robots/robot.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/net/keys.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/time/time.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/simulator.hpp"
#include "srf_simulator/robots/wheeled_robot.hpp"
#include "srf_simulator/robots/flying_robot.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "world/multi_control_world.hpp"
#include "world/world_profile.hpp"

#ifndef MULTI_CONTROL_ARTIFACTS_DIR  // CMake 가 이 ws 의 절대 경로로 넣는다
#define MULTI_CONTROL_ARTIFACTS_DIR "artifacts"
#endif

namespace {
using namespace srf_engine;
namespace render = srf_simulator::render;

constexpr const char* kKinds = "turtlebot|turtlebot-camera|turtlebot-manipulator|drone|drone-lidar";
bool known_kind(const std::string& kind) {
  return kind == "turtlebot" || kind == "turtlebot-camera" || kind == "turtlebot-manipulator" || kind == "drone" || kind == "drone-lidar";
}

// --robots 의 한 항목: 이름:종류[@x,y[,yaw]]
struct RobotSpec {
  std::string name, kind;
  std::optional<msgs::Pose2D> start;
};

std::optional<std::vector<RobotSpec>> parse_robots(const std::string& text) {
  std::vector<RobotSpec> out;
  std::stringstream list(text);
  for (std::string item; std::getline(list, item, ',');) {
    if (item.empty()) continue;
    // "x,y,yaw" 의 쉼표와 구분: @ 뒤 숫자들은 ';' 또는 ':' 로 잇는다 (예: t1:turtlebot@1;2;0)
    RobotSpec spec;
    std::string place;
    if (const auto at = item.find('@'); at != std::string::npos) place = item.substr(at + 1), item = item.substr(0, at);
    const auto colon = item.find(':');
    if (colon == std::string::npos) return std::nullopt;
    spec.name = item.substr(0, colon), spec.kind = item.substr(colon + 1);
    if (spec.name.empty() || !known_kind(spec.kind)) return std::nullopt;
    if (!place.empty()) {
      double x = 0, y = 0, yaw = 0;
      for (char& c : place) c = c == ';' || c == ':' ? ' ' : c;
      std::stringstream numbers(place);
      numbers >> x >> y;
      if (!(numbers >> yaw)) yaw = 0.0;
      spec.start = msgs::Pose2D{x, y, yaw};
    }
    out.push_back(spec);
  }
  if (out.empty()) return std::nullopt;
  return out;
}

// 3D 라이다는 자기 스레드에서 쏜다 (한 바퀴에 수십 ms — 시뮬레이션 걸음을 막지 않게): 걸음이 자리 · 시각을 넘기고, 밀리면 최신 것만 남는다
class Lidar3dWorker {
 public:
  Lidar3dWorker(Node& node, bool noisy, std::uint32_t seed) : node_(node), lidar_(noisy, seed), thread_([this] { loop(); }) {}
  ~Lidar3dWorker() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    ready_.notify_one();
    thread_.join();
  }
  // rays: 이 걸음의 장면 사본 (시뮬레이션 스레드가 만든다 — 라이다 스레드는 그것만 읽는다)
  void shoot(std::shared_ptr<const srf_simulator::RaySnapshot> rays, const SimulatorLidar3d::Mount& mount, double stamp) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      shot_ = Shot{std::move(rays), mount, stamp};
    }
    ready_.notify_one();
  }
  [[nodiscard]] std::string noise_summary() const { return lidar_.noise_summary(); }

 private:
  struct Shot {
    std::shared_ptr<const srf_simulator::RaySnapshot> rays;
    SimulatorLidar3d::Mount mount;
    double stamp = 0.0;
  };
  void loop() {
    for (;;) {
      std::unique_lock<std::mutex> lock(mutex_);
      ready_.wait(lock, [&] { return shot_.has_value() || stop_; });
      if (stop_) return;
      const Shot now = *shot_;
      shot_.reset();
      lock.unlock();
      node_.publish("lidar/points", lidar_.scan(*now.rays, now.mount, now.stamp), QOS_SENSOR_DATA);
    }
  }
  Node& node_;
  SimulatorLidar3d lidar_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::optional<Shot> shot_;
  bool stop_ = false;
  std::thread thread_;
};

// --config 의 devices.yaml 에서 이 로봇 칸: 몸에 붙인 폰 (iphone · android 중 하나) 과 라즈베리파이 카메라 (picam). 값 = 드라이버 노드의 파라미터, 없으면 안 단다
struct ExtraDevices {
  std::string phone;
  std::map<std::string, ParamValue> phone_parameters, picam_parameters;
  std::array<double, 3> phone_rpy{};  // rad
  bool picam = false;
};
ExtraDevices extra_devices(const Json& robot) {
  ExtraDevices out;
  for (const std::string name : {"iphone", "android"}) {
    if (!robot[name].is_object()) continue;
    if (!out.phone.empty()) throw std::runtime_error("devices: iphone 과 android 는 둘 중 하나만");  // 같은 토픽 imu/data
    out.phone = name, out.phone_parameters = to_parameters(robot[name]);
  }
  const auto& rpy = robot["phone_rpy"].as_array();
  for (std::size_t i = 0; i < 3 && i < rpy.size(); ++i) out.phone_rpy[i] = rpy[i].as_double() * math::kPi / 180.0;
  out.picam = robot["picam"].is_object();
  if (out.picam) out.picam_parameters = to_parameters(robot["picam"]);
  return out;
}

// 시뮬레이터에 올린 로봇 하나: 그 로봇의 App · 몸 · 장치 · 엔진
struct Bot {
  std::string name, kind;
  std::unique_ptr<App> app;
  SimRobot sim;
  std::unique_ptr<realsense_srf::sim::SimulatedRealSense> camera;
  std::unique_ptr<srf_simulator::ISimPlugin> phone;      // --config 의 devices 에 적힌 로봇만
  std::unique_ptr<picam_srf::sim::SimulatedPicam> picam;  // 위와 같다
  std::unique_ptr<Node> ui;                  // 진실값 · 3D 라이다를 낸다 (이 로봇 App 에서)
  std::unique_ptr<Lidar3dWorker> lidar3d;
  std::unique_ptr<multi_control::Engine> engine;
  std::unique_ptr<srf_simulator::ISimUiPlugin> panel;  // 이 로봇의 화면 탭 (팔 등)
};
}  // namespace

int main(int argc, char** argv) {
  const Args args(argc, argv);
  if (args.help()) {
    std::printf("usage: multi_control_simulator [--robots 이름:종류[@x;y;yaw],...] [--world room|town|arena|FILE.yaml] [--port 9000] [--artifacts DIR] [--altitude M] [--config FILE] [--security on|off]\n"
                "         [--points-topic NAME|\"\"] [--points-min-height 0.05] [--points-max-height 0.5] [--seed 42] [--speed 1] [--no-noise] [--headless] [--screenshot PATH]\n"
                "  월드와 로봇: configs/worlds/<이름>.yaml (안 주면 room). --robots 를 주면 파일의 로봇 대신 그 로봇들\n"
                "  종류: %s.  예: --robots t1:turtlebot,t2:turtlebot@1.5;0;3.14,d1:drone@0;1.5\n"
                "  로봇 하나 (예전 옵션): [--robot 종류] [--name 이름] — 둘 다 없으면 월드 파일의 로봇\n"
                "  포트: 첫 로봇 --port, 다음 로봇은 +1 씩. 로봇마다 App 의 파일 폴더 = --artifacts/<이름> (지도 = 그 아래 maps — 로봇마다 자기 디스크처럼 겹치지 않게)\n"
                "  --config configs/simulator.yaml: App 설정 — configs.devices 의 파일이 로봇마다 다는 폰 (IMU) · 라즈베리파이 카메라를 고른다. 없으면 아무것도 안 단다. network 절: 보안 · 열쇠 · 붙어도 되는 App. security: true (--security on) 를 적어야 쓴다: 기본은 누구나 붙는다\n"
                "  --points-min-height · --points-max-height: 3D 점 중 이 높이 구간 (바닥에서, m) 만 2D 지도의 장애물이 된다\n",
                kKinds);
    return 0;
  }
  std::vector<RobotSpec> specs;
  if (const auto list = args.value("--robots")) {
    const auto parsed = parse_robots(*list);
    if (!parsed) {
      std::fprintf(stderr, "--robots 는 이름:종류[@x;y;yaw],... (종류: %s)\n", kKinds);
      return 2;
    }
    specs = *parsed;
  } else if (args.value("--robot") || args.value("--name")) {  // 로봇 하나 (예전 옵션)
    RobotSpec one{multi_control::robot_name(args.get("--name", std::string())), args.get("--robot", std::string("turtlebot")), std::nullopt};
    if (!known_kind(one.kind)) {
      std::fprintf(stderr, "--robot 은 %s\n", kKinds);
      return 2;
    }
    specs.push_back(one);
  }
  const bool all_fly = !specs.empty() && std::all_of(specs.begin(), specs.end(), [](const RobotSpec& spec) { return spec.kind.starts_with("drone"); });
  // 월드 파일: 이름 (room · town · arena) 이면 configs/worlds/<이름>.yaml. 드론만이면 지붕 · 빌딩이 있는 마을, 아니면 방
  std::string world_file = args.get("--world", std::string(all_fly ? "town" : "room"));
  if (world_file.find_first_of("./") == std::string::npos) world_file = std::string(MULTI_CONTROL_CONFIGS_DIR) + "/worlds/" + world_file + ".yaml";
  const auto profile = multi_control::sim::world_profile(std::filesystem::path(world_file).stem().string());
  Json devices = Json::object();  // 로봇 이름 → 장치
  const auto config_path = args.value("--config");
  const auto config = config_path ? AppConfig::load(*config_path) : AppConfig();
  const auto security = net::security_argument(args);
  if (const auto listed = config.config("devices")) devices = *listed;
  const int port0 = args.get("--port", 9000);
  const std::string artifacts = args.get("--artifacts", std::string(MULTI_CONTROL_ARTIFACTS_DIR));  // 기본: artifacts — 로봇마다 그 아래 <이름>/ (viz 중앙 서버는 artifacts/viz)
  const auto seed = static_cast<std::uint32_t>(args.get("--seed", 42));
  const bool noisy = !args.flag("--no-noise");
  const bool headless = args.flag("--headless");
  const double speed = args.get("--speed", 1.0);  // 배속 (창의 도구줄로도 바꾼다)
  if (args.value("--screenshot")) qputenv("SRF_SIM_VIEW", "cpu");  // 창을 그림으로 저장할 때는 CPU 렌더러 (GPU 프레임버퍼는 grab 이 못 읽는다)

  std::unique_ptr<QApplication> application;
  sigset_t stop_signals;
  sigemptyset(&stop_signals);
  sigaddset(&stop_signals, SIGINT);
  sigaddset(&stop_signals, SIGTERM);
  if (headless) {
    pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);  // 스레드를 만들기 전에 막아 둔다: Ctrl-C · kill 은 아래 sigwait 가 받는다
  } else {
    application = std::make_unique<QApplication>(argc, argv);
  }

  // 선언 차례 = 수명: 월드 > 로봇들 (App · 장치 플러그인) > 시뮬레이터. 시뮬레이터가 먼저 멈추고 플러그인을 정리한 뒤 로봇들이 사라진다
  // 월드 파일의 로봇을 쓴다. 명령줄에 로봇이 있으면 파일의 로봇 대신 그 로봇들 (configs/robots 의 그 종류)
  std::map<std::string, std::string> packages = config.packages();
  packages.insert({"multi_control_description", std::string(MULTI_CONTROL_DESCRIPTION_DIR) + "/multi_control_description"});
  srf_simulator::WorldConfig world_config;
  std::unique_ptr<multi_control::sim::MultiControlWorld> world_owner;
  try {
    const auto known = srf_simulator::with_simulator_package(packages);
    world_config = srf_simulator::WorldConfig::load(world_file, known);
    if (!specs.empty()) {
      std::erase_if(world_config.objects, [&](const auto& object) { return std::any_of(world_config.robots.begin(), world_config.robots.end(), [&](const auto& robot) { return robot.object == object.name; }); });
      world_config.robots.clear();
    }
    for (std::size_t i = 0; i < specs.size(); ++i) {
      const auto& spec = specs[i];
      const std::string kind = spec.kind == "turtlebot-camera" ? "turtlebot" : spec.kind == "drone-lidar" ? "drone" : spec.kind;
      const std::string file = std::string(MULTI_CONTROL_CONFIGS_DIR) + "/robots/" + kind;
      auto body = srf_simulator::ObjectConfig::load(file + ".yaml", known);
      auto robot = srf_simulator::RobotConfig::load(file + "_robot.yaml", known, body.urdf);
      // 출발 자리 = 지도 원점: 벽면이 지도 칸의 경계에 걸리지 않게 2 cm 비키고, 로봇끼리 0.8 m 씩 띄운다
      const msgs::Pose2D start = spec.start.value_or(msgs::Pose2D{0.02 + 0.8 * static_cast<double>(i), 0.02, 0.0});
      body.name = robot.name = robot.object = spec.name;
      body.pose.x = start.x, body.pose.y = start.y, body.pose.yaw = start.theta;
      if (robot.fly) robot.fly->altitude = profile.drone_altitude;
      if (spec.kind == "turtlebot-camera") devices[spec.name]["lidar"] = Json(false);
      if (spec.kind == "drone-lidar") devices[spec.name]["lidar3d"] = Json(true);
      world_config.objects.push_back(body), world_config.robots.push_back(robot);
    }
    if (world_config.robots.empty()) throw std::runtime_error(world_file + ": robots 에 로봇이 없다");
    if (args.value("--altitude"))
      for (auto& robot : world_config.robots)
        if (robot.fly) robot.fly->altitude = args.get("--altitude", 0.0);
    for (const auto& [name, unused] : devices.as_object())
      if (std::none_of(world_config.robots.begin(), world_config.robots.end(), [&name](const auto& robot) { return robot.name == name; })) std::fprintf(stderr, "[multi_control_sim] devices 의 %s 는 이번에 띄우는 로봇이 아니다\n", name.c_str());
    world_owner = std::make_unique<multi_control::sim::MultiControlWorld>(world_config, profile, [noisy](const srf_simulator::ObjectConfig& body, const srf_simulator::RobotConfig& robot) -> std::unique_ptr<srf_simulator::SimulatorRobot> {
      if (robot.fly) return std::make_unique<srf_simulator::robots::FlyingRobot>(body, robot, noisy, 42U);
      if (robot.arm) return std::make_unique<srf_simulator::robots::ArmRobot>(body, robot, noisy, 42U);
      return std::make_unique<srf_simulator::robots::WheeledRobot>(body, robot, noisy, 42U);
    });
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[multi_control_sim] %s\n", error.what());
    return 2;
  }
  auto& world = *world_owner;
  std::vector<std::unique_ptr<Bot>> bots;
  srf_simulator::Simulator simulator(world);
  const auto time_source = std::make_shared<SimulatedTimeSource>();  // 모든 로봇 App 이 같은 시뮬레이션 시계
  for (std::size_t i = 0; i < world_config.robots.size(); ++i) {
    auto bot = std::make_unique<Bot>();
    const auto& robot = world_config.robots[i];
    const Json& more = std::as_const(devices)[robot.name];  // lidar: false = 2D 라이다를 안 쓴다, lidar3d: true = 드론의 3D 라이다
    const bool flies = robot.fly.has_value(), scans = !flies && more["lidar"].as_bool(true), scans3d = flies && more["lidar3d"].as_bool();
    bot->name = robot.name;
    bot->kind = flies ? (scans3d ? "drone-lidar" : "drone") : robot.arm ? "turtlebot-manipulator" : scans ? "turtlebot" : "turtlebot-camera";
    const int port = port0 + static_cast<int>(i);
    // 로봇의 App: 앱 이름 = 로봇 이름, 포트 따로. 실기 로봇처럼 viz 서버로 붙어 간다 (SRF_VIZ_SERVER=127.0.0.1:9100)
    Context::Options options;
    options.time_source = time_source;
    options.name = bot->name;
    options.artifacts_directory = artifacts;  // 이 로봇 App 의 파일 = artifacts/<로봇 이름>/ (지도 …) — Context 가 이름을 붙여 만든다
    options.packages = packages;  // package:// 메시 (SLAM · 재구성의 자기 몸 거르기)
    options.network.name = options.name;
    options.network.host = "0.0.0.0";
    options.network.port = static_cast<std::uint16_t>(port);
    options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";  // 밖에서 온 cmd_vel 은 twist_mux 를 거친다 (recycling-ws 와 같다)
    if (const char* server = std::getenv("SRF_VIZ_SERVER"); server != nullptr && *server != '\0') options.network.servers.push_back(server);
    config.add_network(options.network, security);  // network 절: 보안 · 열쇠 · 받는 App 의 목록
    bot->app = std::make_unique<App>(nullptr, options);
    Context& context = bot->app->context();

    // 장치 · engine 설정 (robots/)
    const RobotArgs robot_args{context, dynamic_cast<srf_simulator::SimulatorRobot&>(*world.find(robot.object)), robot};
    bot->sim = flies ? make_drone(robot_args, scans3d) : robot.arm ? make_turtlebot_manipulator(robot_args) : make_turtlebot(robot_args);
    if (bot->sim.engine.robot_description.empty()) {
      std::fprintf(stderr, "URDF 를 읽지 못했다 (%s)\n", MULTI_CONTROL_DESCRIPTION_DIR);
      return 1;
    }
    auto& slot = simulator.add_robot(*bot->sim.robot, *bot->app);  // 로봇 ↔ App

    // 하드웨어 시뮬: 이 로봇의 장착 자리에 붙인다
    if (bot->sim.opencr) simulator.add_plugin(*bot->sim.opencr, slot);
    if (bot->sim.lidar) simulator.add_plugin(*bot->sim.lidar, slot);
    const std::string mesh_dir = std::string(MULTI_CONTROL_DESCRIPTION_DIR) + "/multi_control_description/urdf";  // package:// 메시를 찾는 기준 (이 앱의 패키지)
    realsense_srf::sim::SimulatedRealSenseOptions camera_options;
    camera_options.model = realsense_srf::sim::DepthModel::d435();
    camera_options.serial = bot->name;  // 탭 이름 · stats 에 로봇 이름이 나온다
    camera_options.urdf_text = bot->sim.engine.robot_description;
    camera_options.urdf_dir = mesh_dir;
    camera_options.color_link = bot->sim.engine.camera_color_frame, camera_options.depth_link = bot->sim.engine.camera_depth_frame;  // 메시지의 frame_id 와 같은 자리에서 본다
    camera_options.hidden_links = {"end_effector_link"};  // URDF 표시용 빨간 상자 (실물에는 없다)
    camera_options.noisy = noisy;
    camera_options.seed = seed + static_cast<std::uint32_t>(i);
    bot->camera = std::make_unique<realsense_srf::sim::SimulatedRealSense>(camera_options);
    simulator.add_plugin(*bot->camera, slot);  // 장면 = 월드 (SceneSource: 모양 + 열기구 + 로봇들)
    const ExtraDevices extra = extra_devices(devices[bot->name]);
    bot->sim.engine.phone = extra.phone, bot->sim.engine.phone_parameters = extra.phone_parameters, bot->sim.engine.phone_rpy = extra.phone_rpy;
    srf_simulator::sensors::PhoneImuOptions mount;
    mount.position = {0.0, 0.0, 0.15}, mount.rpy = extra.phone_rpy, mount.noisy = noisy, mount.seed = seed + static_cast<std::uint32_t>(i);
    if (extra.phone == "iphone") {
      iphone_srf::sim::SimulatedSensorStreamOptions phone_options;
      mount.rate = phone_options.phone.rate, phone_options.phone = mount;
      auto phone = std::make_unique<iphone_srf::sim::SimulatedSensorStream>(phone_options);
      bot->sim.engine.phone_parameters["usbmuxd_socket"] = phone->usbmuxd_socket();
      bot->phone = std::move(phone);
    } else if (extra.phone == "android") {
      android_srf::sim::SimulatedSensorServerOptions phone_options;
      mount.rate = phone_options.phone.rate, phone_options.phone = mount;
      auto phone = std::make_unique<android_srf::sim::SimulatedSensorServer>(phone_options);
      bot->sim.engine.phone_parameters["port"] = phone->port();
      bot->phone = std::move(phone);
    }
    if (bot->phone) simulator.add_plugin(*bot->phone, slot);
    if (extra.picam) {
      picam_srf::sim::SimulatedPicamOptions picam_options;
      picam_options.urdf_text = bot->sim.engine.robot_description, picam_options.urdf_dir = mesh_dir, picam_options.link = bot->sim.picam_link;
      picam_options.noisy = noisy;
      bot->picam = std::make_unique<picam_srf::sim::SimulatedPicam>(picam_options);
      simulator.add_plugin(*bot->picam, slot);
      bot->sim.engine.picam_parameters = extra.picam_parameters;
      bot->sim.engine.picam_parameters.insert({"frame_id", bot->sim.picam_link});
    }
    auto mesh = std::make_shared<render::RobotMesh>(bot->sim.engine.robot_description, mesh_dir);
    for (const auto& link : camera_options.hidden_links) mesh->hide_link(link);  // 카메라는 월드가 그린 로봇도 본다
    world.add_robot_mesh(*bot->sim.robot, std::move(mesh), bot->sim.joints);

    // engine: 로봇이 정한 설정에 지도 폴더 · 명령줄에서 바꾼 것만 더하고, 하드웨어 시뮬 장치를 넣는다
    auto& engine = bot->sim.engine;
    engine.maps_directory = context.artifacts_directory() + "/maps";
    if (const auto topic = args.value("--points-topic")) engine.points_topic = *topic;  // "" = 클라우드를 안 쓴다 (터틀봇의 라이다만 — 비교용)
    engine.surface_voxel_size = profile.voxel;
    if (flies && profile.town) engine.points_min_height = 0.2, engine.points_max_height = 3.0;  // 마을 위의 드론: 바닥은 빼고 집 · 빌딩 벽이 2D 지도가 된다
    engine.points_min_height = args.get("--points-min-height", engine.points_min_height);
    engine.points_max_height = args.get("--points-max-height", engine.points_max_height);
    // lidar: false (turtlebot-camera): 라이다 장치를 engine 에 안 넣는다 (장치는 몸에 붙어 있다 — URDF 의 라이다 모양도 그대로)
    lds03_srf::LdsDevice* lidar = scans ? bot->sim.lidar.get() : nullptr;
    bot->engine = std::make_unique<multi_control::Engine>(context, bot->sim.opencr.get(), lidar, engine, bot->camera.get(), bot->picam.get());
    bot->ui = std::make_unique<Node>(context, "sim_ui");
    if (bot->sim.lidar3d) bot->lidar3d = std::make_unique<Lidar3dWorker>(*bot->ui, noisy, seed + static_cast<std::uint32_t>(i));
    if (bot->sim.ui) bot->panel = bot->sim.ui(bot->name);
    bots.push_back(std::move(bot));
  }

  // 진실 화면의 장면 (실시간 60 Hz) · 로봇마다 진실값 · 3D 라이다 (10 Hz). 시뮬레이션 스레드 (100 Hz 걸음)
  srf_simulator::SharedScene shared_scene;
  if (profile.view_distance > 0) shared_scene.view_distance = profile.view_distance;  // 경기장: 네 대가 한눈에 · 마을: 지붕 · 빌딩이 한눈에
  // Ctrl+끌기: 이 ws 에서 옮길 수 있는 것은 열기구뿐 (끌기 = 자리 · Shift+끌기 = 높이). 월드는 시뮬레이션 스레드만 만진다
  shared_scene.edits.move = [&simulator, &world](int id, double x, double y) {
    if (id != world.balloon_id()) return;
    simulator.runner().post([&world, x, y](srf_simulator::World&) { world.move_balloon(x, y, std::nullopt); });
  };
  shared_scene.edits.lift = [&simulator, &world](int id, double z, bool hold) {
    if (id != world.balloon_id() || !hold) return;
    simulator.runner().post([&world, z](srf_simulator::World&) { world.move_balloon(std::nullopt, std::nullopt, z); });
  };
  shared_scene.edits.liftable = [&world](int id) { return id == world.balloon_id(); };
  // sim/balloon (첫 로봇 App): 열기구 옮기기 ({"x":…,"y":…,"z":…}) — 창의 Ctrl+끌기와 같은 길. sim_check 가 옮긴 물체 자국을 본다
  const auto balloon_subscription = bots.front()->ui->subscribe<msgs::String>("sim/balloon", [&simulator, &world](const msgs::String& m) {
    const auto number = [&m](const std::string& key) -> std::optional<double> {
      const auto at = m.data.find("\"" + key + "\":");
      if (at == std::string::npos) return std::nullopt;
      return std::strtod(m.data.c_str() + at + key.size() + 3, nullptr);
    };
    const auto x = number("x"), y = number("y"), z = number("z");
    simulator.runner().post([&world, x, y, z](srf_simulator::World&) { world.move_balloon(x, y, z); });
  });
  int step = 0;
  simulator.runner().add_listener([&](srf_simulator::World& current) {
    const bool sense = ++step % 10 == 0;  // 3D 라이다 · 진실값 10 Hz
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (sense) {
      for (auto& bot : bots) {
        const auto* robot = bot->sim.robot;
        if (bot->lidar3d) bot->lidar3d->shoot(std::make_shared<srf_simulator::RaySnapshot>(*current.physics()), SimulatorLidar3d::Mount{robot->pose.x, robot->pose.y, robot->z + 0.07, robot->pose.theta}, current.time());
        char text[200];
        std::snprintf(text, sizeof(text), R"({"robot":{"x":%.4f,"y":%.4f,"z":%.4f,"yaw":%.5f}})", robot->pose.x, robot->pose.y, robot->z, robot->pose.theta);
        bot->ui->publish("sim/truth", msgs::String{text});
      }
    }
    if (wall < shared_scene.next_wall) return;  // 화면에 넘기는 장면은 실시간 60 Hz 까지 (배속을 올려도)
    shared_scene.next_wall = wall + 1.0 / 60.0;
    std::vector<render::Instance> instances;
    world.add_render_instances(instances, true);
    std::vector<srf_simulator::SharedScene::Label> labels;
    for (auto& bot : bots) {  // 로봇 머리 위에 이름 (GPU 화면)
      const auto* robot = bot->sim.robot;
      labels.push_back({{robot->pose.x, robot->pose.y, robot->z + 0.45}, bot->name});
    }
    std::lock_guard<std::mutex> lock(shared_scene.mutex);
    shared_scene.instances = std::move(instances);
    shared_scene.labels = std::move(labels);
  });

  simulator.start();
  simulator.runner().set_speed(speed);
  for (auto& bot : bots) {
    if (!bot->engine->start()) {
      std::fprintf(stderr, "[multi_control_sim] %s engine 시작 실패\n", bot->name.c_str());
      return 1;
    }
  }
  std::printf("[multi_control_sim] 월드 %s (3D 지도 칸 %.0f cm) · 로봇 %zu 대\n", world_file.c_str(), profile.voxel * 100, bots.size());
  for (std::size_t i = 0; i < bots.size(); ++i) {
    const auto& bot = *bots[i];
    std::printf("[multi_control_sim]   %s (%s) · peer 0.0.0.0:%d · 지도 %s · cartographer scan=%s points=%s · camera[%s]%s\n", bot.name.c_str(), bot.kind.c_str(),
                port0 + static_cast<int>(i), bot.sim.engine.maps_directory.c_str(),
                bot.kind == "turtlebot-camera" || !bot.sim.lidar ? "(끔)" : bot.sim.engine.scan_topic.c_str(),
                bot.sim.engine.points_topic.empty() ? "(끔)" : bot.sim.engine.points_topic.c_str(), bot.camera->noise_summary().c_str(),
                bot.lidar3d ? (" lidar3d[" + bot.lidar3d->noise_summary() + "]").c_str() : "");
  }
  std::fflush(stdout);

  if (headless) {
    int signal = 0;
    sigwait(&stop_signals, &signal);
    sigdelset(&stop_signals, SIGTERM);
    pthread_sigmask(SIG_UNBLOCK, &stop_signals, nullptr);  // 두 번째 Ctrl+C 는 끝나기를 기다리지 않는다
  } else {  // 진실 화면 + 오른쪽 탭 (로봇마다 카메라 · 팔) — 위쪽 메뉴에서 로봇 고르기
    realsense_srf::sim::RealSenseSimUiPlugin cameras;  // 붙은 시뮬 RealSense 전부 (탭 이름 = D435 <로봇 이름>). 창보다 먼저 만든다: 창이 사라질 때 탭을 부른다
    srf_simulator::SceneWindow window(shared_scene, simulator.snapshots(), *bots.front()->ui, "cmd_vel_teleop", nullptr,
                                      [&simulator](double next) { simulator.runner().set_speed(next); }, speed);
    window.setWindowTitle(QString::fromStdString("multi-control simulator — " + std::to_string(bots.size()) + " robot(s), " + profile.name));
    window.setAttribute(Qt::WA_ShowWithoutActivating);  // 켜질 때 포커스를 가져가지 않는다 (터미널에 치던 키가 창으로 가지 않게)
    window.set_simulation(&simulator.host());
    window.add_plugin(cameras);
    for (auto& bot : bots) {
      if (bot->panel) window.add_plugin(*bot->panel);
    }
    window.resize(1500, 900);
    window.show();
    if (const auto path = args.value("--screenshot")) {  // 6 초 뒤 창을 그림으로 저장하고 끝낸다 (확인용)
      QTimer::singleShot(6000, &window, [&window, path] {
        window.grab().save(QString::fromStdString(*path));
        QApplication::quit();
      });
    }
    application->exec();
  }
  for (auto& bot : bots) bot->engine->stop();
  for (auto& bot : bots) bot->camera->stop();
  simulator.stop();
  for (auto& bot : bots) bot->lidar3d.reset();
  for (auto& bot : bots) bot->app->shutdown();
  return 0;
}
