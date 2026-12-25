#include <filesystem>
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <sys/types.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iostream>
#include <memory>
#include <numbers>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "srf_engine/app_config.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/env.hpp"
#include "srf/bag/recorder.hpp"
#include "srf_engine/context.hpp"
#ifdef SRF_RECYCLING_WS_WITH_ROS2
#include "ros2_bridge_srf/ros2_bridge.hpp"
#endif
#include "srf_engine/msgs.hpp"
#include "srf_manipulation/nodes/move_group_node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_nav/nodes/collision_monitor_node.hpp"
#include "srf_localization/nodes/ekf_node.hpp"
#include "srf_map/nodes/map_catalog_node.hpp"
#include "srf_map/nodes/map_saver_node.hpp"
#include "srf_map/nodes/map_server_node.hpp"
#include "srf_nav/nodes/behavior_server_node.hpp"
#include "srf_nav/nodes/bt_navigator_node.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"
#include "srf_mux/nodes/twist_mux_node.hpp"
#include "srf_nav/nodes/velocity_smoother_node.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_engine/time/time.hpp"

#include "engine.hpp"
#include "run.hpp"
#include "lds03_srf/lds03_device.hpp"
#include "opencr_srf/opencr_serial.hpp"
#ifdef SRF_RECYCLING_WS_HAS_REALSENSE
#include "realsense_srf/realsense_device.hpp"
#endif

#ifndef SRF_RECYCLING_WS_URDF_PATH
#define SRF_RECYCLING_WS_URDF_PATH "engine/description/srf_recycling_ws_description/urdf/turtlebot3_manipulation.urdf"
#endif
#ifndef SRF_RECYCLING_WS_ARTIFACTS_DIR
#define SRF_RECYCLING_WS_ARTIFACTS_DIR "artifacts"
#endif

namespace {

std::atomic<bool> g_stop{false};

constexpr double kWheelRadius = 0.033;       // m
constexpr double kWheelSeparation = 0.287;   // m (실측)
constexpr double kMaxWheel = 7.8;            // rad/s


std::atomic<bool> g_recording{false};
void request_stop(int signal) {
  if (g_stop.exchange(true) && signal == SIGINT && !g_recording) std::_Exit(130);  // 두 번째 Ctrl+C: 끝나기를 기다리지 않는다 (녹화는 끝까지 써야 한다)
}

std::vector<std::string> local_addresses() {
  std::vector<std::string> result;
  ifaddrs* addresses = nullptr;
  if (::getifaddrs(&addresses) != 0) {
    return result;
  }
  for (ifaddrs* item = addresses; item != nullptr; item = item->ifa_next) {
    if (item->ifa_addr == nullptr || item->ifa_addr->sa_family != AF_INET) {
      continue;
    }
    const auto* address = reinterpret_cast<const sockaddr_in*>(item->ifa_addr);
    const std::uint32_t host = ntohl(address->sin_addr.s_addr);
    if ((host >> 24) == 127) {
      continue;
    }
    char text[INET_ADDRSTRLEN];
    if (::inet_ntop(AF_INET, &address->sin_addr, text, sizeof(text)) != nullptr) {
      result.emplace_back(text);
    }
  }
  ::freeifaddrs(addresses);
  return result;
}

void usage() {
  std::cout << "usage: srf_recycling_ws_real [--opencr PORT] [--lidar PORT] [--port PORT] [--urdf PATH] [--config APP_YAML] [--maps DIR] [--map NAME (기본: 마지막 지도)]\n"
               "                  [--scan-topic NAME] [--scan-rate HZ] [--imu-topic NAME] [--imu-rate HZ]\n"
               "                  [--camera-serial SERIAL] [--camera-rate HZ] [--camera-depth-rate HZ]\n"
               "                  [--camera-width PX] [--camera-height PX] [--camera-color-width PX] [--camera-color-height PX] [--camera-fps N]\n"
               "                  [--camera-quality N] [--camera-color-decimation N] [--camera-depth-decimation N]\n"
               "                  [--executor-threads N]\n"
               "                  [--no-lidar] [--no-camera] [--slam] [--profile full|data-maker]\n"
               "                  [--disable NAMES] [--enable NAMES] [--ros2] [--ros2-namespace NS]\n"
               "  --config: App 설정 파일 (app.yaml — configs.realsense 카메라 값 · packages 메시 경로). 없으면 설정 없이 켠다\n"
               "  --profile: full(기본) | data-maker(라이다·지도·Nav2·MoveIt·AI off)\n"
               "  --disable/--enable: 쉼표 목록. lidar, camera, slam, map, nav2,\n"
               "                      collision, moveit, arm, status,\n"
               "                      system_agent, robot_state_publisher\n"
               "  --slam: SLAM(mapping)을 켠다 (없으면 idle). 원격 viz는 --fixed-frame map\n"
               "  --ros2: ROS 2 브리지를 프로세스 안에서 켠다 (SRF_RECYCLING_WS_WITH_ROS2=ON 빌드만).\n"
               "          ROS /cmd_vel은 cmd_vel_teleop으로 들어가 twist_mux·collision_monitor를 거친다\n"
               "  --ros2-namespace: ROS 2 쪽 토픽 접두어 (예: /pak → /pak/scan)\n"
               "  --record PATH: 로봇 프로세스 안에서 모든 토픽을 MCAP 파일에 녹화 (srf bag info/play로 본다)\n"
               "          network 절: 열쇠 (key_file) 와 붙을 수 있는 App 의 목록 (clients). network.security: true 를 적어야 쓴다: 안 적으면 (기본 끔) 같은 네트워크의 누구나 붙어 명령할 수 있다\n"
               "  --no-announce: UDP 9099로 위치를 알리지 않는다 (srf discover / --server auto에 안 보임)\n"
               "  --camera-rate: 새 프레임 확인 주기 (기본 60Hz, color 는 새 프레임마다 발행 — fps 는 --camera-fps)\n"
               "  --camera-depth-rate: depth Image 발행 상한 (기본 30Hz)\n"
               "  --camera-width/height: D435 depth stream 크기 (기본 640x360 — color 와 같은 16:9), --camera-color-width/height: color stream 크기 (기본 640x360), --camera-fps: 두 stream 공통 (기본 30)\n"
               "  --camera-color-decimation: color 를 더 줄이는 배율 (기본 1: 640x360 그대로 JPEG)\n"
               "  --camera-depth-decimation: depth 축소 배율 (기본 1: 640x360 그대로)\n"
               "env: OPENCR_PORT (/dev/opencr), LIDAR_PORT (auto), SRF_RECYCLING_WS_SERVER_PORT (9000), SRF_RECYCLING_WS_ARTIFACTS_DIR (App 파일 뿌리 → <뿌리>/<App 이름>/), SRF_RECYCLING_WS_MAPS_DIR,\n"
               "     SRF_RECYCLING_WS_SCAN_TOPIC (scan), SRF_RECYCLING_WS_IMU_TOPIC (imu), SRF_RECYCLING_WS_CAMERA (1), SRF_RECYCLING_WS_CAMERA_SERIAL,\n"
               "     SRF_RECYCLING_WS_CAMERA_RATE (5), SRF_RECYCLING_WS_CAMERA_DEPTH_RATE (2), SRF_RECYCLING_WS_EXECUTOR_THREADS (10),\n"
               "     SRF_RECYCLING_WS_DETECT_URL (http://127.0.0.1:8768/detect/<모델>, 검출기 서버: 물체·회수통 bbox + AprilTag — 모델 없으면 viz 에서 고른다)\n";
}

}  // namespace

namespace srf_recycling_ws {

int run_engine(int argc, char** argv, const std::string& default_profile) {
  const srf_engine::Args args(argc, argv);
  if (args.help()) {
    usage();
    return 0;
  }
  std::string profile = args.get("--profile", srf_engine::env::get("SRF_RECYCLING_WS_PROFILE", default_profile));
  if (profile.empty()) profile = default_profile;
  if (profile != "full" && profile != "data-maker") {
    std::cerr << "[srf_recycling_ws] 모르는 profile: " << profile << " (full|data-maker)\n";
    return 2;
  }
  const bool data_maker = profile == "data-maker";
  const auto parse_names = [](const std::string& text) {
    std::set<std::string> names;
    std::istringstream stream(text);
    std::string name;
    while (std::getline(stream, name, ',')) {
      const auto begin = name.find_first_not_of(" \t\r\n");
      if (begin == std::string::npos) continue;
      const auto end = name.find_last_not_of(" \t\r\n");
      names.insert(name.substr(begin, end - begin + 1));
    }
    return names;
  };
  const auto disabled = parse_names(args.get("--disable", srf_engine::env::get("SRF_RECYCLING_WS_DISABLE", "")));
  const auto enabled = parse_names(args.get("--enable", srf_engine::env::get("SRF_RECYCLING_WS_ENABLE", "")));
  std::printf("[srf_recycling_ws] profile=%s disable=%s enable=%s\n", profile.c_str(),
              args.get("--disable", srf_engine::env::get("SRF_RECYCLING_WS_DISABLE", "")).c_str(),
              args.get("--enable", srf_engine::env::get("SRF_RECYCLING_WS_ENABLE", "")).c_str());
  // 인자 > 환경 변수 > 기본값
  std::string opencr_port;
  std::string lidar_port;
  std::string urdf_path;
  std::string config_path;  // --config <app.yaml>: App 설정 (카메라 값 · package:// 표). 없으면 설정 없음 — 몰래 찾지 않는다
  std::string maps_dir;
  std::string startup_map;
  int server_port = 9000;
  bool enable_lidar = true;
  bool enable_camera = true;
  bool slam = false;
  bool enable_ros2 = false;
  std::string record_path;
  bool announce = true;
  std::string ros2_namespace;
  std::string scan_topic;
  std::string imu_topic;
  std::string camera_serial;
  double scan_rate = 10.0;
  double imu_rate = 50.0;
  double camera_rate = 60.0;  // 새 프레임 확인 주기 (Hz) — 스트림보다 빨라야 안 놓친다. color 발행 fps 는 --camera-fps
  double camera_depth_rate = 30.0;
  int camera_width = 640;  // depth 도 color 와 같은 640x360 (사용자 2026-12-10) — Min-Z 는 424x240 의 ~8.4 cm 에서 ~12.7 cm 로 는다
  int camera_height = 360;
  int camera_color_width = 640;  // 분리수거: 검출기는 color 640x360 (16:9)
  int camera_color_height = 360;
  int camera_fps = 30;  // D435 color · depth 640x360 모두 30 Hz 가 있다. 발행도 30 Hz
  [[maybe_unused]] int camera_quality = 70;
  int camera_color_decimation = 1;
  int camera_depth_decimation = 1;  // depth 640x360 그대로 (color 와 같은 크기 — 그래도 렌즈 자리가 달라 정렬은 따로 한다)
  int executor_threads = 10;
  try {
    opencr_port = args.get("--opencr", srf_engine::env::get("OPENCR_PORT", "/dev/opencr"));
    lidar_port = args.get("--lidar", srf_engine::env::get("LIDAR_PORT", ""));
    urdf_path = args.get("--urdf", SRF_RECYCLING_WS_URDF_PATH);
    config_path = args.get("--config", std::string());
    maps_dir = args.get("--maps", srf_engine::env::get("SRF_RECYCLING_WS_MAPS_DIR", ""));  // 없으면 이 App 폴더의 maps/ (Context 를 만든 뒤)
    startup_map = args.get("--map", std::string());  // 없으면 마지막 지도 (maps/map.json)
    server_port = args.get("--port", srf_engine::env::get("SRF_RECYCLING_WS_SERVER_PORT", 9000));
    enable_lidar = !args.flag("--no-lidar");
    enable_camera = srf_engine::env::flag("SRF_RECYCLING_WS_CAMERA", true) && !args.flag("--no-camera");
    slam = args.flag("--slam");
    if (data_maker) {
      // 데이터 수집: 라이다·지도·SLAM 없이 주행·매니플레이터·카메라만.
      // 카메라는 --no-camera / SRF_RECYCLING_WS_CAMERA=0 을 존중한다.
      enable_lidar = false;
      slam = false;
    }
    const auto set_local = [&](const std::string& name, bool& value) {
      if (disabled.count(name) != 0) value = false;
      if (enabled.count(name) != 0) value = true;
    };
    set_local("lidar", enable_lidar);
    set_local("camera", enable_camera);
    set_local("slam", slam);
    enable_ros2 = srf_engine::env::flag("SRF_RECYCLING_WS_ROS2", false) || args.flag("--ros2");
    record_path = args.get("--record", "");
    announce = srf_engine::env::flag("SRF_RECYCLING_WS_ANNOUNCE", true) && !args.flag("--no-announce");
    ros2_namespace = args.get("--ros2-namespace", srf_engine::env::get("SRF_RECYCLING_WS_ROS2_NAMESPACE", ""));
    scan_topic = args.get("--scan-topic", srf_engine::env::get("SRF_RECYCLING_WS_SCAN_TOPIC", "scan"));
    imu_topic = args.get("--imu-topic", srf_engine::env::get("SRF_RECYCLING_WS_IMU_TOPIC", "imu"));
    camera_serial = args.get("--camera-serial", srf_engine::env::get("SRF_RECYCLING_WS_CAMERA_SERIAL", ""));
    scan_rate = args.get("--scan-rate", scan_rate);
    imu_rate = args.get("--imu-rate", imu_rate);
    camera_rate = args.get("--camera-rate", srf_engine::env::get("SRF_RECYCLING_WS_CAMERA_RATE", camera_rate));
    camera_depth_rate = args.get("--camera-depth-rate", srf_engine::env::get("SRF_RECYCLING_WS_CAMERA_DEPTH_RATE", camera_depth_rate));
    camera_width = args.get("--camera-width", camera_width);
    camera_height = args.get("--camera-height", camera_height);
    camera_color_width = args.get("--camera-color-width", camera_color_width);
    camera_color_height = args.get("--camera-color-height", camera_color_height);
    camera_fps = args.get("--camera-fps", camera_fps);
    camera_quality = args.get("--camera-quality", camera_quality);
    camera_color_decimation = args.get("--camera-color-decimation", camera_color_decimation);
    camera_depth_decimation = args.get("--camera-depth-decimation", camera_depth_decimation);
    executor_threads = args.get("--executor-threads", srf_engine::env::get("SRF_RECYCLING_WS_EXECUTOR_THREADS", executor_threads));
  } catch (const std::invalid_argument& error) {
    std::cerr << "[srf_recycling_ws] " << error.what() << "\n";
    usage();
    return 2;
  }
  for (const auto& list : {args.unknown(), args.positional()}) {
    if (!list.empty()) {
      std::cerr << "unknown argument: " << list.front() << "\n";
      usage();
      return 2;
    }
  }
  if (executor_threads < 0 || executor_threads > 64) {
    std::cerr << "[srf_recycling_ws] executor-threads는 0..64 범위여야 한다\n";
    return 2;
  }
  if (!(scan_rate > 0.0) || !(imu_rate > 0.0) ||
      (enable_camera &&
       (!(camera_rate > 0.0) || !(camera_depth_rate > 0.0) || camera_width <= 0 ||
        camera_height <= 0 || camera_color_width <= 0 || camera_color_height <= 0 || camera_fps <= 0 || camera_color_decimation <= 0 ||
        camera_depth_decimation <= 0))) {
    std::cerr << "[srf_recycling_ws] scan/imu/camera rate·해상도·decimation은 0보다 커야 한다\n";
    return 2;
  }

  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);

  srf_engine::Context::Options options;
  // SRF_ROBOT_NAME: 로봇 여럿을 한 viz 로 다룰 때 앱 이름 = 로봇 이름 (multi-control-ws 의 run.sh 가 호스트명을 넣는다). 없으면 예전 이름
  const std::string app_name = srf_engine::env::get("SRF_ROBOT_NAME", "srf_recycling_ws");
  options.name = app_name;
  options.executor_threads = static_cast<std::size_t>(executor_threads);
  options.time_source = std::make_shared<srf_engine::SystemTimeSource>();
  options.artifacts_directory = srf_engine::env::get("SRF_RECYCLING_WS_ARTIFACTS_DIR", SRF_RECYCLING_WS_ARTIFACTS_DIR);  // → <뿌리>/<App 이름>/ (configs · maps · schedule)
  if (server_port > 0) {
    options.network.name = app_name;
    options.network.host = "0.0.0.0";
    options.network.port = static_cast<std::uint16_t>(server_port);
    // Viz의 텔레옵은 cmd_vel로 오지만 로봇에서는 cmd_vel_teleop으로 받아야 한다.
    options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";
    options.network.announce = announce;
    // SRF_VIZ_SERVER=<PC>:9100: 로봇이 viz-web 서버로 먼저 붙는다 (끊기면 1초마다 다시). multi-control-ws 의 run.sh 가 준다
    if (const std::string server = srf_engine::env::get("SRF_VIZ_SERVER", ""); !server.empty()) options.network.servers.push_back(server);
    // 느린 Wi-Fi: 카메라 큰 프레임이 odom/명령을 막지 않게 조각내고 송신 버퍼를 제한한다.
    options.network.fragment_threshold = 32 * 1024;
    options.network.socket_send_buffer = 128 * 1024;
  }
  srf_engine::AppConfig app_config;
  if (!config_path.empty()) {
    try {
      app_config = srf_engine::AppConfig::load(config_path);
      if (server_port > 0) app_config.add_network(options.network);  // 열쇠 · 받는 App 의 목록 · 붙을 서버의 공개키
      options.packages = app_config.packages();  // package:// (cartographer · 재구성의 자기 몸 거르기 메시)
    } catch (const std::exception& error) {
      std::cerr << "[srf_recycling_ws] --config " << config_path << ": " << error.what() << "\n";
      return 2;
    }
    std::printf("[srf_recycling_ws] App 설정: %s (packages %zu 개)\n", config_path.c_str(), options.packages.size());
  }
  srf_engine::Context context(options);
  if (maps_dir.empty()) maps_dir = (std::filesystem::path(context.artifacts_directory()) / "maps").string();
  // 로봇마다 다른 카메라 값 (시리얼 · 해상도 …): --config 의 configs.realsense 가 가리키는 파일. 명령줄 인자 · 환경 변수가 있으면 그것이 이긴다
  {
    try {
      const auto realsense = app_config.config("realsense");
      const srf_engine::Json config = realsense.value_or(srf_engine::Json::object());
      const auto number = [&](const char* key, const char* flag, int& value) {
        if (config.contains(key) && !args.value(flag)) value = static_cast<int>(config[key].as_int(value));
      };
      if (config.contains("serial") && !args.value("--camera-serial") && srf_engine::env::get("SRF_RECYCLING_WS_CAMERA_SERIAL", "").empty())
        camera_serial = config["serial"].as_string();
      number("width", "--camera-width", camera_width);
      number("height", "--camera-height", camera_height);
      number("color_width", "--camera-color-width", camera_color_width);
      number("color_height", "--camera-color-height", camera_color_height);
      number("fps", "--camera-fps", camera_fps);
      number("jpeg_quality", "--camera-quality", camera_quality);
      number("color_decimation", "--camera-color-decimation", camera_color_decimation);
      number("depth_decimation", "--camera-depth-decimation", camera_depth_decimation);
      if (config.contains("rate") && !args.value("--camera-rate")) camera_rate = config["rate"].as_double(camera_rate);  // 발행 주기 상한 (새 프레임 확인 Hz)
      if (config.contains("depth_rate") && !args.value("--camera-depth-rate")) camera_depth_rate = config["depth_rate"].as_double(camera_depth_rate);
      if (realsense) std::printf("[srf_recycling_ws] 카메라 설정: configs.realsense (시리얼 %s)\n", camera_serial.empty() ? "첫 장치" : camera_serial.c_str());
    } catch (const std::exception& error) {
      std::cerr << "[srf_recycling_ws] configs.realsense: " << error.what() << "\n";
      return 2;
    }
  }

  // bag 녹화: 노드(Engine)보다 먼저 시작해 생성 중 latched 토픽도 담는다.
  std::unique_ptr<srf::bag::Recorder> recorder;
  if (!record_path.empty()) {
    g_recording = true;
    srf::bag::RecorderOptions record_options;
    record_options.path = record_path;
    recorder = std::make_unique<srf::bag::Recorder>(std::move(record_options));
    recorder->start(context);
  }

  // ROS 2 브리지: 노드(Engine)보다 먼저 시작해 생성 중 latched 토픽(map, tf_static)도 넘긴다.
#ifdef SRF_RECYCLING_WS_WITH_ROS2
  std::unique_ptr<ros2_bridge_srf::Ros2Bridge> ros2_bridge;
  if (enable_ros2) {
    ros2_bridge_srf::Ros2BridgeOptions bridge_options;
    bridge_options.ros_namespace = ros2_namespace;
    for (auto& route : bridge_options.topics) {
      if (route.topic == "cmd_vel") {
        // 이 로봇의 SRF cmd_vel은 collision_monitor를 거친 최종 출력이다. ROS 명령은 teleop 입력으로 받는다.
        route.ros_topic = ros2_namespace + "/cmd_vel";
        route.topic = "cmd_vel_teleop";
      }
    }
    ros2_bridge = std::make_unique<ros2_bridge_srf::Ros2Bridge>(std::move(bridge_options));
    ros2_bridge->start(context);
    std::printf("[srf_recycling_ws] ROS 2 bridge: on (namespace '%s')\n", ros2_namespace.c_str());
  }
#else
  if (enable_ros2) {
    std::cerr << "[srf_recycling_ws] --ros2: ROS 2 브리지 없이 빌드됨 (SRF_RECYCLING_WS_WITH_ROS2=ON으로 빌드)\n";
    return 2;
  }
#endif

  if (const auto* peer = context.peer_network()) {
    const int port = static_cast<int>(peer->port());
    std::printf("[srf_recycling_ws] peer listen: 0.0.0.0:%d\n", port);
    const auto addresses = local_addresses();
    if (addresses.empty()) {
      std::printf("[srf_recycling_ws] peer: <pi-ip>:%d\n", port);
    } else {
      for (const auto& address : addresses) {
        std::printf("[srf_recycling_ws] peer: %s:%d\n", address.c_str(), port);
      }
    }
    std::printf("[srf_recycling_ws] Viz: --server <ip>:%d\n", port);
    std::fflush(stdout);
  }

  opencr_srf::OpenCrSerial opencr(kWheelRadius, kWheelSeparation, std::move(opencr_port), 115200,
                                0.02, 0.5, -1.0, -1.0, kMaxWheel);
  std::unique_ptr<lds03_srf::Lds03Device> lidar;
  if (enable_lidar) {
    lidar = std::make_unique<lds03_srf::Lds03Device>(std::move(lidar_port), true);  // 몸통 필터는 Lds03Node 파라미터 (engine.cpp)
  }
  realsense_srf::RealSenseCamera* camera = nullptr;
#ifdef SRF_RECYCLING_WS_HAS_REALSENSE
  std::unique_ptr<realsense_srf::RealSenseDevice> camera_owner;
  if (enable_camera) {
    realsense_srf::RealSenseDevice::Options camera_options;
    camera_options.serial = camera_serial;
    camera_options.width = camera_width;
    camera_options.height = camera_height;
    camera_options.color_width = camera_color_width;
    camera_options.color_height = camera_color_height;
    camera_options.fps = camera_fps;
    camera_options.jpeg_quality = camera_quality;
    camera_options.color_decimation = camera_color_decimation;
    camera_options.depth_decimation = camera_depth_decimation;
    camera_owner = std::make_unique<realsense_srf::RealSenseDevice>(std::move(camera_options));
    camera = camera_owner.get();
  }
#else
  if (enable_camera) {
    std::fprintf(stderr, "[srf_recycling_ws] RealSense 없이 빌드됨 — camera를 끈다 (librealsense2 필요)\n");
    enable_camera = false;
  }
#endif

  srf_recycling_ws::EngineOptions engine_options;
  engine_options.urdf_path = urdf_path;
  engine_options.maps_dir = maps_dir;
  // 영속: 스케줄 (<App 폴더>/schedule/), 마지막 지도·위치 (maps/map.json) — 다시 켜면 그 지도·그 자리에서 이어서
  engine_options.schedule_dir =
      srf_engine::env::get("SRF_RECYCLING_WS_SCHEDULE_DIR", (std::filesystem::path(maps_dir) / ".." / "schedule").lexically_normal().string());
  engine_options.map_state_file = (std::filesystem::path(maps_dir) / "map.json").lexically_normal().string();
  engine_options.map_restore = "map_and_pose";
  engine_options.startup_map = startup_map;
  engine_options.slam = slam;
  engine_options.enable_moveit = true;
  engine_options.enable_map = true;
  engine_options.enable_arm = true;
  engine_options.enable_status = true;
  engine_options.scan_topic = scan_topic;
  engine_options.scan_frame = "base_scan";
  engine_options.scan_period = 1.0 / scan_rate;
  engine_options.imu_topic = imu_topic;
  engine_options.imu_frame = "imu_link";
  engine_options.imu_period = 1.0 / imu_rate;
  engine_options.enable_camera = enable_camera;
  engine_options.camera_period = 1.0 / camera_rate;
  engine_options.camera_depth_period = 1.0 / camera_depth_rate;
  // 물체 검출 (검출기 서버 호출 · 마커) 은 PC 의 object-detector 가 한다 (srf_recycling_ws_object_detector --server <이 로봇>)
  if (data_maker) {
    // data-maker/engines/engine-pi: 엔진 라이브러리의 노드 조합만 바꾼다.
    engine_options.enable_moveit = false;
    engine_options.enable_map = false;
    engine_options.enable_nav2 = false;
    engine_options.enable_collision_monitor = false;
    engine_options.enable_system_agent = false;
    engine_options.enable_status = true;
    engine_options.enable_arm = true;
    engine_options.enable_camera = enable_camera;
    engine_options.enable_robot_state_publisher = true;
    engine_options.slam = false;
    engine_options.map_restore = "off";
    std::printf("[srf_recycling_ws] data-maker engine: lidar/map/nav2/moveit/AI off; base+arm+cameras on\n");
  }
  const auto set_option = [&](const std::string& name, bool& value) {
    if (disabled.count(name) != 0) value = false;
    if (enabled.count(name) != 0) value = true;
  };
  set_option("moveit", engine_options.enable_moveit);
  set_option("map", engine_options.enable_map);
  set_option("nav2", engine_options.enable_nav2);
  set_option("collision", engine_options.enable_collision_monitor);
  set_option("arm", engine_options.enable_arm);
  set_option("camera", engine_options.enable_camera);
  set_option("status", engine_options.enable_status);
  set_option("system_agent", engine_options.enable_system_agent);
  set_option("robot_state_publisher", engine_options.enable_robot_state_publisher);
  engine_options.slam = slam;
  engine_options.control_read_period = 0.02;
  engine_options.control_write_period = 0.02;
  engine_options.control_period = 0.01;

  srf_recycling_ws::Engine engine(context, opencr, lidar.get(), engine_options, camera);
  if (!engine.start()) {
    std::cerr << "[srf_recycling_ws] 엔진 시작 실패\n";
    return 1;
  }
  std::printf("[srf_recycling_ws] sensors: scan=%s %.1fHz, imu=%s %.1fHz\n", scan_topic.c_str(),
              scan_rate, imu_topic.c_str(), imu_rate);
  if (camera) {
    std::printf("[srf_recycling_ws] camera: color=%s %.1fHz %dx%d, depth=%s %.1fHz %dx%d\n",
                engine_options.camera_color_topic.c_str(), std::min(static_cast<double>(camera_fps), camera_rate),  // 발행 = 스트림 fps 와 확인 주기 중 작은 것
                camera_color_width / std::max(1, camera_color_decimation),
                camera_color_height / std::max(1, camera_color_decimation),
                engine_options.camera_depth_topic.c_str(), camera_depth_rate,
                camera_width / std::max(1, camera_depth_decimation),
                camera_height / std::max(1, camera_depth_decimation));
  } else {
    std::printf("[srf_recycling_ws] camera: off\n");
  }
  std::printf("[srf_recycling_ws] executor threads: %d\n", executor_threads);
  std::printf("[srf_recycling_ws] SLAM: %s\n", slam ? "mapping" : "idle");
  std::printf("[srf_recycling_ws] maps: %s\n", maps_dir.c_str());
  std::printf("[srf_recycling_ws] 실행. Ctrl+C로 정지한다.\n");
  std::fflush(stdout);
  constexpr auto kPeriod = std::chrono::milliseconds(10);
  auto next = std::chrono::steady_clock::now();
  while (!g_stop.load()) {
    engine.log_status();
    next += kPeriod;
    std::this_thread::sleep_until(next);
    const auto now = std::chrono::steady_clock::now();
    if (now - next > std::chrono::milliseconds(250)) {
      next = now;
    }
  }

  std::printf("[srf_recycling_ws] 정지 중...\n");
  std::fflush(stdout);
#ifdef SRF_RECYCLING_WS_WITH_ROS2
  if (ros2_bridge) {
    ros2_bridge->shutdown();  // 노드보다 먼저 멈춘다
  }
#endif
  engine.stop();
  if (recorder) {
    recorder->shutdown();  // 쌓인 것을 다 쓰고 파일을 닫는다
  }
  context.shutdown();
  std::printf("[srf_recycling_ws] 종료\n");
  return 0;
}

}  // namespace srf_recycling_ws
