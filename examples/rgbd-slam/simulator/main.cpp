// rgbd-slam ws 의 시뮬레이터: 손에 든 RealSense (+ 라즈베리파이) 로 큰 사무실을 걸으며 SLAM 한다 (진실 화면 창이 뜬다, --headless 면 창 없이).
//   월드 · 렌더 · 진실 화면 · 시뮬 카메라 는 전부 라이브러리 것이다 (tests/simulator 와 같은 짜임):
//     srf-simulator  data/worlds/office.yaml (사무실 30 × 18 m) · robots::FlyingRobot (손에 든 몸, 벽에 막히고 자유롭게 걷는다) · SceneWindow (진실 화면)
//     realsense-srf/simulator  SimulatedRealSenseHardware — engine 에 넣으면 실기와 같은 RealSenseNode 가 탄다
//   robots/     handheld: 손에 든 카메라 (odom · IMU 는 쓰지 않는다)    walker.hpp  걷는 사람 (웨이포인트 + 손 흔들림)
//   엔진 (RealSenseNode · 재구성 · cartographer · 지도 노드 …) 은 ../engine 이 띄운다 — 여기는 장치만 만들어 넣는다.
//   토픽: cmd_vel_teleop (Viz 텔레옵 · 창의 키보드 → twist_mux → cmd_vel → 몸) · sim/truth (진실 자세 JSON — walk_check 가 SLAM 추정과 비교한다)
#include <QApplication>
#include <QTimer>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <map>
#include <numbers>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "realsense_simulator_panel.hpp"
#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"
#include "android_srf/nodes/sensor_server/sensor_server_node.hpp"
#include "android_srf/simulator/simulated_sensor_server.hpp"
#include "iphone_srf/nodes/sensor_stream/sensor_stream_node.hpp"
#include "iphone_srf/simulator/simulated_sensor_stream.hpp"
#include "robots/robot.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/keys.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include <random>
#include "srf_tf/tf_topics.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/simulator.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "routes.hpp"
#include "walker.hpp"
#include "engine/engine_options_json.hpp"
#include "srf/bag/recorder.hpp"
#include "srf_engine/app_config.hpp"
#include <unistd.h>

#ifndef RGBD_SLAM_MAPS_DIR  // CMake 가 이 ws 의 절대 경로로 넣는다
#define RGBD_SLAM_MAPS_DIR "artifacts/maps"
#endif

namespace {
// 몸 하나에 카메라 여럿 (turtlebot2 · handheld2) 이 언제 찍을지를 정한다 (라이브러리 CameraMount 는 모두 매 틱 부른다): 진짜 마운트에 하나를 걸고 카메라마다 자리 (Slot) 를 준다.
//   alternate: 촬영 틱마다 카메라를 번갈아 (실기처럼 서로 동기가 아니다 — 두 장의 시각이 한 틱 (33 ms) 어긋나 point_cloud_merge 의 움직임 보정을 쓴다, 카메라마다 15 Hz)
//   아니면 같은 틱에 모두 (inter_cam_sync 로 묶은 카메라 — 같은 시각)
class SharedCameraMount {
 public:
  class Slot final : public srf_simulator::mounts::CameraMount {
   public:
    Slot(SharedCameraMount& owner, std::size_t index) : owner_(owner), index_(index) {}
    void set_camera_callback(const void*, std::function<void(double)> callback) override { owner_.set(index_, std::move(callback)); }
    [[nodiscard]] srf_engine::msgs::Pose2D base_pose() const override { return owner_.mount_.base_pose(); }
    [[nodiscard]] std::map<std::string, double> joint_positions() const override { return owner_.mount_.joint_positions(); }
    [[nodiscard]] double base_height() const override { return owner_.mount_.base_height(); }
    [[nodiscard]] std::array<double, 2> base_tilt() const override { return owner_.mount_.base_tilt(); }

   private:
    SharedCameraMount& owner_;
    std::size_t index_;
  };

  SharedCameraMount(srf_simulator::mounts::CameraMount& mount, std::size_t cameras, bool alternate) : mount_(mount), alternate_(alternate), callbacks_(cameras) {
    for (std::size_t i = 0; i < cameras; ++i) slots_.push_back(std::make_unique<Slot>(*this, i));
    mount_.set_camera_callback(this, [this](double time) { tick(time); });
  }
  ~SharedCameraMount() { mount_.set_camera_callback(this, {}); }
  [[nodiscard]] Slot& slot(std::size_t i) { return *slots_[i]; }

 private:
  void set(std::size_t i, std::function<void(double)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    callbacks_[i] = std::move(callback);
  }
  void tick(double time) {
    std::vector<std::function<void(double)>> now;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (alternate_) now.push_back(callbacks_[next_++ % callbacks_.size()]);
      else if (next_++ % (callbacks_.size() + 1) == 0) now = callbacks_;  // 같이 찍기: 틱 N+1 번에 한 번 (둘 = 10 Hz) — 렌더 (한 쌍 ~35 ms) 가 밀리면 카메라 하나가 장을 몰아서 버린다 (늦은 job 은 새것으로 바뀐다)
    }
    for (const auto& callback : now)
      if (callback) callback(time);
  }

  srf_simulator::mounts::CameraMount& mount_;
  bool alternate_;
  std::mutex mutex_;
  std::vector<std::function<void(double)>> callbacks_;
  std::vector<std::unique_ptr<Slot>> slots_;
  std::size_t next_ = 0;
};

// --phone: 몸에 묶은 가짜 폰 (드라이버의 sim/) 과 그것을 읽는 진짜 드라이버 노드. 폰의 참값은 sim/phone (Imu, 잰 때의 시뮬레이션 시각)
struct Phone {
  std::unique_ptr<srf_simulator::ISimPlugin> device;  // Simulator 보다 오래 산다
  std::unique_ptr<srf_engine::Node> node;
};
template <class Device, class DriverNode, class Options>
Phone make_phone(srf_engine::Node& ui, Options options, const srf_simulator::sensors::PhoneImuOptions& mount, const std::string& name,
                 const std::function<std::map<std::string, srf_engine::ParamValue>(const Device&)>& address) {
  options.phone.position = mount.position, options.phone.rpy = mount.rpy, options.phone.seed = mount.seed, options.phone.noisy = mount.noisy;
  auto device = std::make_unique<Device>(options);
  device->set_truth_callback([&ui](const srf_engine::msgs::Imu& truth) { ui.publish("sim/phone", truth, srf_engine::QOS_SENSOR_DATA); });
  auto node = std::make_unique<DriverNode>(ui.context(), name, address(*device));
  return {std::move(device), std::move(node)};
}

constexpr double kVoxel = 0.1;       // 3D 지도 칸 (m) — 30 × 18 m 사무실이라 크게 (map_surface 메시지가 4 MiB 를 넘지 않게)
}  // namespace

constexpr const char* kUsage =
    "usage: rgbd_slam_simulator [--body handheld|turtlebot|turtlebot2|handheld2|handheld4|handheld_lidar] [--no-motion-compensation] [--walk loop|once|off] [--speed-walk 0.6] [--tilt-deg 10] [--walk-delay 5] [--port 9000] [--secret-key-file FILE] [--security on|off] [--maps DIR]\n"
    "         [--no-visual] [--seed 42] [--speed 1] [--no-noise] [--headless] [--screenshot PATH]\n"
    "         [--phone none|iphone|android] [--phone-rpy 0,0,0] [--wave 0]\n"
    "  --walk: 사람이 office 를 한 바퀴 걷는다 (loop = 계속 돈다, once = 한 바퀴 뒤 멈춘다, off = 키보드 · Viz 텔레옵으로만). 기본 loop\n"
    "  --phone: 몸에 묶은 가짜 폰의 IMU 를 진짜 드라이버 노드로 받아 imu/data 로 낸다 (--record 에도 담는다). --phone-rpy: 묶은 각도 (도, URDF 의 rpy 차례)\n"
    "  --wave N: 손 몸이 걷기 전에 좌우 · 위아래 · 옆으로 N 번씩 흔든다 (폰이 묶인 각도 찾기 — rgbd_slam_phone_align)\n"
    "  --odometry icp|rgb|rgb-imu: 손 몸의 odom 을 무엇으로 재나. icp = 깊이 (기본), rgb = 색 영상만 (크기 모름 — configs/visual_odometry.yaml 의 camera_height 를 주면 미터), rgb-imu = 색 영상 + 폰 (--phone 과 같이).\n"
    "    rgb · rgb-imu 는 깊이를 쓰지 않아 2D · 3D 지도가 없다: odom 과 특징점 지도 (map_surface) 만\n"
    "  --no-visual: 시각 오도메트리를 끄고 depth 매칭만 (비교용)\n"
    "  --body turtlebot2: 터틀봇 + 앞 · 뒤 RealSense 둘 (서로 동기 아님 → point_cloud_merge 가 바퀴 odom 으로 움직임 보정)\n"
    "  --body handheld2: 손에 든 RealSense 둘 (앞 + 왼쪽 60°, 같은 순간에 찍는다)\n"
    "  --body handheld4: 손에 든 RealSense 넷 (0 · 90 · 180 · 270° = 360° depth 고리, 같은 순간에 찍는다 — 넷이면 6 Hz)\n"
    "  --body handheld_lidar: 손에 든 3D 라이다 (Livox Mid-360 꼴 360° × -7 ~ 52°, 10 Hz · 2 만 광선, livox/lidar) — 카메라 없음, ICP odom + cartographer 가 그 구름만\n"
    "    --lidar-pattern nonrepetitive|rings (기본 nonrepetitive) · --lidar-rays 20000 (한 장 광선) · --lidar-rings 32 (rings 만)\n"
    "  --no-motion-compensation: 카메라 둘을 합칠 때 움직임 보정을 끈다 (비교용 — 돌 때 두 카메라가 어긋나는 것을 본다)\n"
    "  --config configs/app.yaml: App 설정 — configs.cartographer 의 값이 cartographer_node 파라미터를 덮는다\n"
    "  --allow-no-texture-points: 색 화각 (70°) 밖의 깊이 점 (90° 까지) 도 rgb 0 으로 구름에 넣는다 (realsense2_camera 의 pointcloud.allow_no_texture_points)\n"
    "  --record FILE.mcap: SLAM 없이 (드라이버만) 재생에 필요한 토픽 (카메라 구름 · tf · tf_static · robot_description · sim/truth · 엔진 설정) 을 담는다 → rgbd_slam_replay\n"
    "  --duration S: 시뮬레이션 S 초 뒤 끝낸다 (기록 파일을 닫고)\n"
    "  --world office|coworking|maze|classroom|FILE.yaml: 월드 파일 (configs/simulator/worlds — 물건, 몸의 출발 자리와 높이) 과 그 월드의 걷는 길 (routes.hpp — 루프가 닫히고 제자리 360° · 뒤돌아보기가 든다). 기본 office\n"
    "    다른 이름의 파일에는 길이 없다: 걷지 않는다 (--walk off)\n"
    "    classroom: 실물 녹화 (2026-12-22) 를 흉내낸 어수선한 방 — 0.8 m/s 로 한 바퀴 (60 초쯤), 카메라 수평, 맨벽 앞을 지난다\n"
    "  --tilt-deg D: 손 몸의 카메라가 아래로 기운 각. 기본은 월드가 정한다 (classroom 0, 나머지 10)\n"
    "  --seed N: 월드 (물건마다의 모양 · 색. 자리는 그대로) 와 센서 잡음이 같이 쓴다. 기본 42\n";

int main(int argc, char** argv) {
  using namespace srf_engine;
  const Args args(argc, argv);
  if (args.help()) {
    std::printf("%s", kUsage);
    return 0;
  }
  if (const auto unknown = args.not_in(kUsage); !unknown.empty()) {
    std::fprintf(stderr, "unknown option: %s (--help)\n", unknown.front().c_str());
    return 2;
  }
  const int port = args.get("--port", 9000);
  const std::string body_name = args.get("--body", std::string("handheld"));
  if (body_name != "handheld" && body_name != "turtlebot" && body_name != "turtlebot2" && body_name != "handheld2" && body_name != "handheld4" && body_name != "handheld_lidar") {
    std::fprintf(stderr, "--body 는 handheld · turtlebot · turtlebot2 · handheld2 · handheld4 · handheld_lidar 중 하나다 (받은 것: %s)\n", body_name.c_str());
    return 1;
  }
  const bool turtlebot = body_name == "turtlebot" || body_name == "turtlebot2";  // 터틀봇: 카메라가 0.3 m 높이 · 바퀴 odom 이 있다 (SLAM 은 여전히 점구름만)
  const std::string maps = args.get("--maps", std::string(RGBD_SLAM_MAPS_DIR));
  const auto seed = static_cast<std::uint32_t>(args.get("--seed", 42));
  const bool noisy = !args.flag("--no-noise");
  const bool headless = args.flag("--headless");
  const std::string phone_name = args.get("--phone", std::string("none"));
  const std::string odometry = args.get("--odometry", std::string("icp"));
  if ((odometry != "icp" && odometry != "rgb" && odometry != "rgb-imu") || (odometry != "icp" && body_name != "handheld") || (odometry == "rgb-imu" && phone_name == "none")) {
    std::fprintf(stderr, "--odometry 는 icp · rgb · rgb-imu 중 하나다. rgb · rgb-imu 는 --body handheld 에서만, rgb-imu 는 --phone iphone|android 와 같이 쓴다\n");
    return 1;
  }
  std::array<double, 3> phone_rpy{};  // rad
  if (const std::string text = args.get("--phone-rpy", std::string("0,0,0")); (phone_name != "none" && phone_name != "iphone" && phone_name != "android") ||
                                                                             std::sscanf(text.c_str(), "%lf,%lf,%lf", &phone_rpy[0], &phone_rpy[1], &phone_rpy[2]) != 3) {
    std::fprintf(stderr, "--phone 은 none · iphone · android, --phone-rpy 는 도 셋 (예: 90,0,37) 이다\n");
    return 1;
  }
  for (double& angle : phone_rpy) angle *= std::numbers::pi / 180.0;
  const double speed = args.get("--speed", 1.0);  // 배속 (창의 도구줄로도 바꾼다)
  std::string walk_mode = args.get("--walk", std::string("loop"));
  const std::string record_path = args.get("--record", std::string());
  const double duration = args.get("--duration", 0.0);
  const std::string config_path = args.get("--config", std::string());
  std::string world_file = args.get("--world", std::string("office"));  // 이름이면 configs/simulator/worlds/<이름>.yaml
  if (world_file.find_first_of("./") == std::string::npos) world_file = std::string(RGBD_SLAM_CONFIGS_DIR) + "/simulator/worlds/" + world_file + ".yaml";
  const std::string world_name = std::filesystem::path(world_file).stem().string();
  walk::WorldRoute route;
  if (!walk::world_route(world_name, turtlebot, route) && walk_mode != "off") {
    std::fprintf(stderr, "[rgbd_slam_sim] %s 의 걷는 길이 없다 (simulator/routes.hpp): 걷지 않는다\n", world_name.c_str());
    walk_mode = "off";
  }
  std::unique_ptr<srf_simulator::World> world_owner;
  srf_simulator::RobotConfig body_config;
  try {
    const auto paths = srf_simulator::with_simulator_package(config_path.empty() ? srf_simulator::Paths() : AppConfig::load(config_path).paths());
    auto world_config = srf_simulator::WorldConfig::load(world_file, paths);
    if (args.value("--seed") || !world_config.seed) world_config.seed = srf_simulator::Seed{seed};
    if (world_config.robots.size() != 1 || !world_config.robots[0].fly) throw std::runtime_error(world_file + ": robots 에는 떠다니는 몸 (fly) 하나만 둔다");
    if (turtlebot) {
      const auto written = world_config.robots[0].object;
      world_config.robots[0] = srf_simulator::RobotConfig::load(std::string(RGBD_SLAM_CONFIGS_DIR) + "/simulator/robots/turtlebot.yaml", paths);
      world_config.robots[0].name = world_config.robots[0].object.name = written.name, world_config.robots[0].object.pose = written.pose;
    }
    body_config = world_config.robots[0];
    world_owner = std::make_unique<srf_simulator::World>(world_config, [&](const srf_simulator::RobotConfig& robot) -> std::unique_ptr<srf_simulator::SimulatorRobot> {
      if (turtlebot) return std::make_unique<srf_simulator::robots::FlyingRobot>(robot, noisy, 42U);
      return make_handheld_body(robot, noisy, seed, args.get("--wave", 0));
    });
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[rgbd_slam_sim] %s\n", error.what());
    return 1;
  }
  srf_simulator::World& world = *world_owner;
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

  Context::Options options;
  options.time_source = std::make_shared<SimulatedTimeSource>();
  options.name = "rgbd_slam_sim";
  options.network.name = options.name;
  options.network.host = "0.0.0.0";
  options.network.port = static_cast<std::uint16_t>(port);
  options.network.secret_key = net::secret_key_argument(args);
  options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";  // 밖에서 온 cmd_vel 은 twist_mux 를 거친다 (recycling-ws 와 같다)
  (config_path.empty() ? AppConfig() : AppConfig::load(config_path)).add_network(options.network, net::security_argument(args));  // network 절: 보안 · 열쇠 · 받는 App 의 목록 (녹화할 때도)
  if (odometry == "rgb-imu") options.parameters["visual_odometry"] = {{"imu_time_offset", 0.010}};  // 가짜 폰의 값: 시각이 둘 다 10 ms 늦다
  if (!config_path.empty() && record_path.empty()) {  // cartographer 파라미터 (--record 는 SLAM 을 안 띄운다): configs/cartographer.yaml (코드 값보다 세다)
    const auto app_config = AppConfig::load(config_path);
    if (const auto cartographer = app_config.config("cartographer")) options.parameters["cartographer_node"] = to_parameters(*cartographer);
    // ICP odom 파라미터 — 몸 → 파일: handheld_lidar = icp_odometry_lidar (CT-ICP), RealSense 손 몸 = icp_odometry (지면 분리), turtlebot 은 바퀴 odom (ICP 없음)
    const bool wheel_body = body_name == "turtlebot" || body_name == "turtlebot2";
    if (!wheel_body)
      if (const auto visual = app_config.config("visual_odometry"); visual && odometry != "icp")
        for (const auto& [key, value] : to_parameters(*visual)) options.parameters["visual_odometry"][key] = value;
    if (!wheel_body && odometry == "icp")
      if (const auto icp = app_config.config(body_name == "handheld_lidar" ? "icp_odometry_lidar" : "icp_odometry")) options.parameters["icp_odometry"] = to_parameters(*icp);
  }
  if (args.flag("--allow-no-texture-points"))
    for (const auto* camera : {"realsense", "camera_front", "camera_left", "camera_rear", "camera_right"}) options.parameters[camera]["pointcloud.allow_no_texture_points"] = true;
  App app(nullptr, options);
  Context& context = app.context();

  // 지도 원점 = 출발 자리 (월드 파일의 pose): 벽면이 지도 칸의 경계에 걸리지 않게 2 cm 비킨다
  const RobotArgs robot_args{context, dynamic_cast<srf_simulator::robots::FlyingRobot&>(*world.find(body_config.name)), noisy, args, body_config.fly->altitude, args.get("--tilt-deg", route.tilt_deg)};
  SimRobot bot = body_name == "turtlebot"    ? make_turtlebot(robot_args)
                 : body_name == "turtlebot2" ? make_turtlebot2(robot_args)
                 : body_name == "handheld2"  ? make_handheld2(robot_args)
                 : body_name == "handheld4"  ? make_handheld4(robot_args)
                 : body_name == "handheld_lidar" ? make_handheld_lidar(robot_args)
                                             : make_handheld(robot_args);
  if (args.flag("--no-motion-compensation")) bot.engine.merge_fixed_frame = "";
  srf_simulator::SimulatorRobot* robot = bot.robot;
  if (bot.engine.robot_description.empty()) {
    std::fprintf(stderr, "URDF 를 읽지 못했다: %s\n", RGBD_SLAM_DESCRIPTION_DIR);
    return 1;
  }
  bot.engine.maps_directory = maps;
  bot.engine.odometry = odometry;
  bot.engine.camera_depth_period = 0.5 / 30.0;  // 실기 (rgbd_slam_real) 처럼 오는 장마다. 렌더가 밀리면 --speed 를 낮춘다 (밀린 장은 버린다)
  bot.engine.surface_voxel_size = kVoxel;
  bot.engine.visual = !args.flag("--no-visual") && !bot.engine.lidar;  // 3D 라이다는 색이 없다

  // 사무실 빛: 천장 조명 아래 실내 (tests/simulator 와 같은 값) — 진실 화면 · 카메라가 같은 값을 쓴다
  srf_simulator::render::Lighting office_light;
  office_light.key = 0.55F;
  office_light.fill = 0.15F;
  office_light.sky = {0.62F, 0.62F, 0.64F};
  office_light.ground = {0.42F, 0.41F, 0.40F};
  realsense_srf::simulator::SimulatedRealSenseOptions camera_options;  // 시뮬 RealSense D435: 손 몸의 카메라 자리 (FlyingRobot 의 CameraMount) 에 붙는다
  camera_options.urdf_text = bot.engine.robot_description;
  camera_options.urdf_dir = RGBD_SLAM_DESCRIPTION_DIR;
  camera_options.color_link = camera_options.depth_link = "camera_rgb_optical_frame";
  camera_options.noisy = noisy;
  camera_options.seed = seed;
  camera_options.lighting = office_light;
  if (noisy) camera_options.exposure = 0.03, camera_options.auto_exposure_target = 105.0;  // 실물 121005 · 130220: 실내 노출 약 30 ms · 밝기는 0.3 초쯤에 따라온다
  camera_options.model.depth_width = 424, camera_options.model.depth_height = 240;  // 실기 손 몸 (rgbd_slam_real) 과 같게: 848×480 을 2 로 솎는다
  camera_options.model.min_z = 0.169;  // 848 폭에서는 이보다 가까운 면이 안 나온다 (실물 녹화 20261223-134922)
  // 구름을 만드는 화각 = 렌더하는 카메라의 화각 (640×360 기준 초점거리에서)
  const auto fov_deg = [](double pixels, double focal) { return 2.0 * std::atan(pixels / 2.0 / focal) * 180.0 / std::numbers::pi; };
  bot.engine.camera_color_hfov_deg = fov_deg(640.0, camera_options.model.color.fx);
  bot.engine.camera_depth_hfov_deg = fov_deg(640.0, camera_options.model.depth.fx);
  bot.engine.camera_depth_vfov_deg = fov_deg(360.0, camera_options.model.depth.fy);
  // 카메라 여럿 (bot.engine.cameras): 카메라마다 자기 광학 프레임 · 일련번호, 몸의 카메라 마운트를 나눠 쓴다 (turtlebot2 는 번갈아, handheld2 는 같은 순간)
  auto* body = static_cast<srf_simulator::robots::FlyingRobot*>(robot);
  std::unique_ptr<SharedCameraMount> shared_mount;
  if (!bot.engine.cameras.empty()) shared_mount = std::make_unique<SharedCameraMount>(*body, bot.engine.cameras.size(), body_name == "turtlebot2");
  std::vector<std::unique_ptr<realsense_srf::simulator::SimulatedRealSenseHardware>> cameras;
  std::vector<realsense_srf::RealSenseBaseHardware*> devices;
  const std::size_t camera_count = bot.engine.lidar ? 0 : std::max<std::size_t>(1, bot.engine.cameras.size());  // 3D 라이다 몸은 RealSense 가 없다
  for (std::size_t i = 0; i < camera_count; ++i) {
    auto options = camera_options;
    if (!bot.engine.cameras.empty()) {
      options.color_link = options.depth_link = bot.engine.cameras[i] + "_color_optical_frame";
      options.serial = "sim_" + bot.engine.cameras[i];  // diagnostics 에서 카메라를 가른다
      options.seed = seed + static_cast<std::uint32_t>(i);
    }
    cameras.push_back(std::make_unique<realsense_srf::simulator::SimulatedRealSenseHardware>(options));
    devices.push_back(cameras.back().get());
  }
  realsense_srf::simulator::SimulatedRealSenseHardware* camera = cameras.empty() ? nullptr : cameras[0].get();
  // --record: SLAM 노드 없이 원재료만 담는다 (기록에 SLAM 의 tf 가 섞이지 않게). 엔진보다 먼저 켜야 tf_static · robot_description (latched) 도 담긴다
  std::unique_ptr<srf::bag::Recorder> recorder;
  if (!record_path.empty()) {
    bot.engine.slam = false;
    srf::bag::RecorderOptions record;
    record.path = record_path;
    record.compress = true;
    record.topics = {srf_tf::TF_TOPIC_NAME, srf_tf::TF_STATIC_TOPIC_NAME, ROBOT_DESCRIPTION_TOPIC_NAME, "sim/truth", rgbd_slam::ENGINE_OPTIONS_TOPIC};
    if (bot.engine.cameras.empty()) record.topics.insert(record.topics.end(), {bot.engine.camera_points_topic, bot.engine.camera_color_topic, "camera/color/camera_info"});  // 색 영상: visual_odometry 재생
    for (const auto& c : bot.engine.cameras) record.topics.push_back(c + "/depth/color/points");
    if (phone_name != "none") record.topics.insert(record.topics.end(), {"imu/data", "sim/phone"});
    recorder = std::make_unique<srf::bag::Recorder>(record);
    recorder->start(context);
  }
  rgbd_slam::Engine engine(context, bot.engine, devices);
  if (recorder) {
    auto recorded = bot.engine;
    recorded.slam = true;  // 재생은 SLAM 을 띄운다
    auto info = rgbd_slam::to_json(recorded);
    info["body"] = body_name;
    info["seed"] = static_cast<std::int64_t>(seed);
    info["world"] = world_name;
    context.topics().publish(rgbd_slam::ENGINE_OPTIONS_TOPIC, msgs::String{info.dump()}, QOS_LATCHED);
  }

  srf_simulator::SharedScene shared_scene;
  shared_scene.holonomic = !turtlebot;
  shared_scene.view_distance = 14.0;
  shared_scene.lighting = office_light;
  Node ui(context, "sim_ui");  // 진실값 · 창의 조종을 낸다

  srf_tf::StaticTransformBroadcaster phone_tf(ui);  // 실기에서는 rgbd_slam_phone_align 이 찾는 값 — 여기서는 안다
  Phone phone;
  if (phone_name != "none") {
    srf_simulator::sensors::PhoneImuOptions mount;
    mount.position = {0.0, 0.0, 0.08}, mount.rpy = phone_rpy, mount.seed = seed, mount.noisy = noisy;
    using Address = std::map<std::string, ParamValue>;
    if (phone_name == "iphone")
      phone = make_phone<iphone_srf::simulator::SimulatedSensorStream, iphone_srf::SensorStreamNode>(ui, iphone_srf::simulator::SimulatedSensorStreamOptions{}, mount, "sensor_stream",
                                                                                               [](const auto& device) { return Address{{"usbmuxd_socket", device.usbmuxd_socket()}}; });
    else
      phone = make_phone<android_srf::simulator::SimulatedSensorServer, android_srf::SensorServerNode>(ui, android_srf::simulator::SimulatedSensorServerOptions{}, mount, "sensor_server",
                                                                                                 [](const auto& device) { return Address{{"port", device.port()}}; });
    msgs::TransformStamped mounted;
    mounted.header.frame_id = "base_link", mounted.child_frame_id = "imu_link";
    mounted.transform.translation = {mount.position[0], mount.position[1], mount.position[2]};
    mounted.transform.rotation = math::from_rpy(phone_rpy[0], phone_rpy[1], phone_rpy[2]);
    phone_tf.send_transform(mounted);
  }

  // 걷는 사람: 시뮬레이션 걸음마다 진실 자리로 다음 명령을 낸다 (--walk off 면 안 걷는다 — 키보드 · Viz 텔레옵)
  const bool walking = walk_mode != "off";
  // 터틀봇은 같은 길을 굴러간다 (흔들림 없이, 터틀봇 속도)
  walk::Walker walker(route.route, args.get("--speed-walk", turtlebot ? 0.22 : route.speed), walk_mode != "once", args.get("--walk-delay", 5.0) + (turtlebot ? 0.0 : wave_seconds(args.get("--wave", 0))),
                      turtlebot ? walk::Sway{0.0, 0.0, 0.0, 0.0, 0.0} : walk::Sway{}, route.reach);
  struct { double x = 0, y = 0, t = 0; bool warned = false, finished = false; } progress;  // 걷기가 막혔나 (20 s 동안 10 cm 도 못 갔다) · 한 바퀴 끝
  srf_tf::TransformBroadcaster odom_tf(ui);
  // 바퀴 + IMU EKF odom (터틀봇, 실기 robot_localization 꼴): 거리는 바퀴 (+2 % 지름 오차 · 걸음마다 잡음), 방향은 자이로 (배율 +0.5 % · 바이어스 0.1°/s · 잡음)
  struct { double x = 0, y = 0, yaw = 0, tx = 0, ty = 0, tyaw = 0; bool started = false; } odom;
  std::mt19937 odom_rng(seed);
  std::normal_distribution<double> odom_noise(0.0, 1.0);
  srf_simulator::Simulator simulator(context, world, *robot);
  if (!shared_mount) {
    if (camera != nullptr) simulator.add_plugin(*camera);
  } else {
    const auto* scene = dynamic_cast<const srf_simulator::render::SceneSource*>(&world);
    for (std::size_t i = 0; i < cameras.size(); ++i) cameras[i]->attach(shared_mount->slot(i), scene, &world);
  }
  if (phone.device) simulator.add_plugin(*phone.device);
  for (auto& sensor : bot.sensors) simulator.add_plugin(*sensor);  // 3D 라이다 (handheld_lidar): 걸음마다 자세를 받아 장마다 구름을 낸다
  int step = 0;
  simulator.runner().add_listener([&](srf_simulator::World& current) {  // 100 Hz 걸음
    if (walking) {
      const auto command = walker.step(robot->pose.x, robot->pose.y, robot->pose.theta, current.time());
      body->set_command(command);
      const double now = current.time();
      if (walker.spinning() || std::hypot(robot->pose.x - progress.x, robot->pose.y - progress.y) > 0.1) progress.x = robot->pose.x, progress.y = robot->pose.y, progress.t = now;
      if (!walker.done() && now > args.get("--walk-delay", 5.0) + wave_seconds(args.get("--wave", 0)) + 1.0 && now - progress.t > 20.0 && !progress.warned) {
        progress.warned = true;
        std::printf("[rgbd_slam_sim] 걷기가 막혔다? t=%.1f 웨이포인트 %zu 앞 (%.2f, %.2f) 에서 20 s 동안 못 갔다\n", now, walker.target(), robot->pose.x, robot->pose.y);
        std::fflush(stdout);
      }
      if ((walker.done() || walker.laps() > 0) && !progress.finished) {
        progress.finished = true;
        std::printf("[rgbd_slam_sim] 한 바퀴 끝 t=%.1f (%.2f, %.2f)\n", now, robot->pose.x, robot->pose.y);
        std::fflush(stdout);
      }
    }
    if (turtlebot && step % 2 == 0) {  // 바퀴 odom 50 Hz: odom → base_footprint
      const double tx = robot->pose.x, ty = robot->pose.y, tyaw = robot->pose.theta;
      if (odom.started) {
        const double c = std::cos(odom.tyaw), s = std::sin(odom.tyaw);
        const double forward = c * (tx - odom.tx) + s * (ty - odom.ty);  // 몸 앞으로 간 거리
        const double turn = std::remainder(tyaw - odom.tyaw, 2.0 * 3.14159265358979323846);
        const double ds = noisy ? forward * 1.02 + 0.002 * std::abs(forward) / 0.01 * 0.1 * odom_noise(odom_rng) : forward;
        const double dt = 0.02, gyro_bias = 0.1 * 3.14159265358979323846 / 180.0;  // 50 Hz
        const double dth = noisy ? turn * 1.005 + gyro_bias * dt + 0.0002 * odom_noise(odom_rng) : turn;
        odom.x += ds * std::cos(odom.yaw + 0.5 * dth), odom.y += ds * std::sin(odom.yaw + 0.5 * dth), odom.yaw += dth;
      }
      odom.tx = tx, odom.ty = ty, odom.tyaw = tyaw, odom.started = true;
      msgs::TransformStamped t;
      t.header.frame_id = "odom", t.header.stamp = ui.now(), t.child_frame_id = "base_footprint";
      t.transform.translation = {odom.x, odom.y, 0.0};
      t.transform.rotation = {0.0, 0.0, std::sin(0.5 * odom.yaw), std::cos(0.5 * odom.yaw)};
      odom_tf.send_transform(t);
    }
    if (duration > 0.0 && ui.now() >= duration) {  // --duration: 한 번만 끝내기를 부른다 (아래 정리 길로 — 기록 파일이 닫힌다)
      static bool stopping = false;
      if (!stopping) {
        stopping = true;
        if (headless) kill(getpid(), SIGTERM);
        else QMetaObject::invokeMethod(application.get(), [] { QApplication::quit(); }, Qt::QueuedConnection);
      }
    }
    if (++step % 10 == 0) {  // 진실값 10 Hz
      const auto truth = body->base_pose();  // 카메라가 달린 몸의 자세 (손 흔들림까지)
      char text[400];
      std::snprintf(text, sizeof(text), R"({"t":%.4f,"robot":{"x":%.4f,"y":%.4f,"z":%.4f,"yaw":%.5f,"roll":%.5f,"pitch":%.5f},"walk":{"target":%zu,"laps":%d,"spin":%s}})", ui.now(), truth.x, truth.y,
                    body->base_height(), truth.theta, body->base_tilt()[0], body->base_tilt()[1], walker.target(), walker.laps(), walker.spinning() ? "true" : "false");  // t: 시뮬레이션 시각 (merge_check 가 구름 시각의 진실 자세를 보간한다)
      ui.publish("sim/truth", msgs::String{text});
    }
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (wall < shared_scene.next_wall) return;  // 화면에 넘기는 장면은 실시간 60 Hz 까지 (배속을 올려도)
    shared_scene.next_wall = wall + 1.0 / 60.0;
    std::vector<srf_simulator::render::Instance> instances, overhead;
    srf_simulator::render::add_basic_world_instances(current, instances, &overhead);
    srf_simulator::render::add_visual_instances(robot->state().visuals, -1, instances);
    std::lock_guard<std::mutex> lock(shared_scene.mutex);
    shared_scene.instances = std::move(instances);
    shared_scene.overhead = std::move(overhead);
  });
  simulator.start();
  simulator.runner().set_speed(speed);
  if (!engine.start()) {
    std::fprintf(stderr, "[rgbd_slam_sim] engine 시작 실패\n");
    return 1;
  }
  std::printf("[rgbd_slam_sim] 월드 %s (seed %u · 3D 지도 칸 %.0f cm) · 걷기 %s\n", world_name.c_str(), seed, kVoxel * 100, walking ? walk_mode.c_str() : "off");
  std::printf("[rgbd_slam_sim] %s (손 높이 %.1f m) · peer 0.0.0.0:%d · 지도 폴더 %s\n", bot.camera_title.c_str(), bot.engine.hold_height, port, maps.c_str());
  if (odometry != "icp") std::printf("[rgbd_slam_sim] odom: %s — 깊이 · 지도 없이 odom 과 특징점 지도 (map_surface) 만\n", odometry == "rgb" ? "색 영상만 (크기 모름)" : "색 영상 + 폰 IMU");
  else std::printf("[rgbd_slam_sim] cartographer: points 만 (높이 %.2f ~ %.2f m 가 2D 지도로) · 시각 오도메트리 %s · odom 은 고정 (움직임을 모른다)\n", bot.engine.points_min_height,
              bot.engine.points_max_height, bot.engine.visual ? "켬" : "끔");
  std::printf("[rgbd_slam_sim] noise: camera[%s]\n", camera != nullptr ? camera->noise_summary().c_str() : "없음");
  std::fflush(stdout);

  if (headless) {
    int signal = 0;
    sigwait(&stop_signals, &signal);
    sigdelset(&stop_signals, SIGTERM);
    if (!recorder) pthread_sigmask(SIG_UNBLOCK, &stop_signals, nullptr);  // 두 번째 Ctrl+C 는 끝나기를 기다리지 않는다
  } else {  // 진실 화면 + 오른쪽 탭 (카메라 color · depth) — 키보드 (WASD) 는 cmd_vel_teleop 로
    std::vector<std::unique_ptr<realsense_srf::simulator::RealSenseSimulatorUiPlugin>> camera_tabs;  // 창보다 먼저 만든다: 창이 사라질 때 탭을 부른다
    srf_simulator::SceneWindow window(shared_scene, simulator.snapshots(), ui, "cmd_vel_teleop", nullptr, [&simulator](double next) { simulator.runner().set_speed(next); }, speed);
    window.setWindowTitle("rgbd-slam simulator — office");
    window.setAttribute(Qt::WA_ShowWithoutActivating);  // 켜질 때 포커스를 가져가지 않는다 (터미널에 치던 키가 창으로 가지 않게)
    window.set_simulation(&simulator.host());
    for (auto& c : cameras) {
      camera_tabs.push_back(std::make_unique<realsense_srf::simulator::RealSenseSimulatorUiPlugin>(c.get()));
      window.add_plugin(*camera_tabs.back());
    }
    window.resize(1500, 900);
    window.show();
    if (const auto path = args.value("--screenshot")) {  // 4 초 뒤 창을 그림으로 저장하고 끝낸다 (확인용)
      QTimer::singleShot(4000, &window, [&window, path] {
        window.grab().save(QString::fromStdString(*path));
        QApplication::quit();
      });
    }
    application->exec();
  }
  engine.stop();  // 카메라도 멈춘다
  simulator.stop();
  if (recorder) {
    recorder->shutdown();
    const auto s = recorder->stats();
    std::printf("[rgbd_slam_sim] 기록 %s: 메시지 %llu · 버림 %llu · 코덱 없음 %llu · %.1f MB\n", record_path.c_str(), static_cast<unsigned long long>(s.recorded),
                static_cast<unsigned long long>(s.dropped), static_cast<unsigned long long>(s.unsupported), static_cast<double>(s.bytes) / 1e6);
  }
  app.shutdown();
  return 0;
}
