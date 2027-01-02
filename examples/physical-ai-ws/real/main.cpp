// 실기 로봇 프로그램 (leader · follower 같은 바이너리): 장치 (OpenCR · LDS-03 · RealSense) 를 열고 시뮬과 같은 Engine 에 넣는다.
//   physical_ai_robot --name follower --config artifacts/follower/configs/app.yaml
#include <cstdlib>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <thread>

#include "engine.hpp"
#include "lds03_srf/hardware/lds03_hardware.hpp"
#include "opencr_srf/hardware/opencr_hardware.hpp"
#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#ifdef PHYSICAL_AI_HAS_REALSENSE
#include "realsense_srf/hardware/realsense_hardware.hpp"
#endif
#include "robot_config.hpp"
#include "srf/bag/recorder.hpp"
#include "srf_engine/time/system_time_source.hpp"
#include "srf_engine/util/args.hpp"

namespace {
std::atomic<bool> g_stop{false};
std::atomic<bool> g_recording{false};
void request_stop(int signal) {
  if (g_stop.exchange(true) && signal == SIGINT && !g_recording) std::_Exit(130);  // 두 번째 Ctrl+C: 끝나기를 기다리지 않는다 (녹화는 끝까지 써야 한다)
}

int run(const srf_engine::Args& args) {
  using namespace physical_ai;
  const std::string name = args.get("--name", ""), config_path = args.get("--config", "");
  const std::string opencr_port = args.get("--opencr", "/dev/opencr"), lidar_port = args.get("--lidar", ""), urdf = args.get("--urdf", std::string(PHYSICAL_AI_URDF)), record = args.get("--record", "");
  const bool with_lidar = !args.flag("--no-lidar");
  const int port = args.get("--port", 9000);
  if (name.empty() || config_path.empty() || !args.unknown().empty()) {
    std::fprintf(stderr, "%s\n", args.unknown().empty() ? "--name 과 --config 가 있어야 한다 (--help)" : ("모르는 인자: " + args.unknown().front()).c_str());
    return 2;
  }
  const auto config = RobotConfig::load(config_path);

  srf_engine::Context::Options options;
  options.name = options.network.name = name;
  options.executor_threads = 4;
  options.time_source = std::make_shared<srf_engine::SystemTimeSource>();
  options.packages = config.app.packages();
  options.network.host = "0.0.0.0";
  options.network.port = static_cast<std::uint16_t>(port);
  options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";  // 밖에서 온 cmd_vel 은 twist_mux 를 거친다
  options.network.fragment_threshold = 32 * 1024;               // 느린 Wi-Fi: 카메라 프레임이 명령을 막지 않게 (recycling-ws 와 같다)
  options.network.socket_send_buffer = 128 * 1024;
  config.app.add_network(options.network);
  srf_engine::Context context(options);
  std::unique_ptr<srf_engine::Context> link;
  if (config.leader) link = make_leader_link(*config.leader, options.time_source, config.app);

  std::unique_ptr<srf::bag::Recorder> recorder;
  if (!record.empty()) {
    g_recording = true;
    srf::bag::RecorderOptions bag;
    bag.path = record, bag.topics = recorded_topics();
    recorder = std::make_unique<srf::bag::Recorder>(bag);
    recorder->start(context);  // 노드보다 먼저: 켤 때 한 번 내는 토픽 (robot_description · tf_static) 도 담는다
  }

  EngineOptions engine_options;
  engine_options.robot_description = read_urdf(urdf);
  engine_options.gripper_mask = std::string(PHYSICAL_AI_GRIPPER_MASKS) + "/real_realsense_gripper_ignore_mask.json";
  engine_options.leader_follower = config.leader_follower;

  opencr_srf::OpenCrHardware opencr(engine_options.wheel_radius, engine_options.wheel_separation, opencr_port, 115200, 0.02, 0.5, -1.0, -1.0, 7.8);  // 바퀴 부호는 recycling-ws 와 같다
  std::unique_ptr<lds03_srf::Lds03Hardware> lidar;
  if (with_lidar) lidar = std::make_unique<lds03_srf::Lds03Hardware>(lidar_port);
  std::unique_ptr<realsense_srf::RealSenseBaseHardware> camera, desk_camera;  // 설정 파일이 있는 것만
#ifdef PHYSICAL_AI_HAS_REALSENSE
  const auto open = [&config](const char* name, bool depth) -> std::unique_ptr<realsense_srf::RealSenseBaseHardware> {
    const auto file = config.app.config(name);
    if (!file) return nullptr;
    realsense_srf::RealSenseHardware::Options options;
    options.serial = (*file)["serial"].as_string();
    options.color_width = static_cast<int>((*file)["color_width"].as_int(640));
    options.color_height = static_cast<int>((*file)["color_height"].as_int(360));
    options.fps = static_cast<int>((*file)["fps"].as_int(30));
    options.enable_depth = depth;
    return std::make_unique<realsense_srf::RealSenseHardware>(options);
  };
  camera = open("realsense", true), desk_camera = open("desk_realsense", false);
#else
  if (config.app.config("realsense") || config.app.config("desk_realsense")) std::fprintf(stderr, "[physical_ai] RealSense 없이 빌드됨 (librealsense2) — 카메라를 끈다\n");
#endif

  {
    Engine engine(context, opencr, lidar.get(), camera.get(), desk_camera.get(), link.get(), engine_options);
    if (!engine.start()) throw std::runtime_error("엔진을 시작하지 못했다");
    std::printf("[physical_ai] %s :%d · OpenCR %s%s\n", name.c_str(), port, opencr_port.c_str(), config.leader ? (" · 리더 " + config.leader->address).c_str() : "");
    std::fflush(stdout);
    while (!g_stop.load()) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    engine.stop();
    if (link) link->shutdown();  // 리더의 콜백이 노드보다 먼저 멈춘다
  }
  if (recorder) recorder->shutdown();
  context.shutdown();
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--no-lidar"});
  if (args.help()) {
    std::printf("usage: physical_ai_robot --name NAME --config APP_YAML [--opencr /dev/opencr] [--lidar PORT | --no-lidar] [--port 9000] [--record FILE.mcap] [--urdf PATH]\n");
    return 0;
  }
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  try {
    return run(args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[physical_ai] %s\n", error.what());
    return 1;
  }
}
