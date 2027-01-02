// 실기 app: 로봇 위에서 돈다. 진짜 장치 (OpenCR · LDS-03 · RealSense) 를 열어 시뮬과 같은 Engine 에 넣는다. twin 을 위해 따로 하는 일은 없다 (./run-real.sh)
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <thread>

#include "engine/engine.hpp"
#include "engine/app.hpp"
#include "lds03_srf/hardware/lds03_hardware.hpp"
#include "opencr_srf/hardware/opencr_hardware.hpp"
#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#ifdef TWIN_TEST_HAS_REALSENSE
#include "realsense_srf/hardware/realsense_hardware.hpp"
#endif
#include "srf_engine/util/args.hpp"

namespace {
std::atomic<bool> g_stop{false};

int run(const srf_engine::Args& args) {
  const auto config = srf_engine::AppConfig::load(args.get("--config", ""));
  const std::string opencr_port = args.get("--opencr", "/dev/opencr"), lidar_port = args.get("--lidar", "");
  const int port = args.get("--port", 9000);
  auto app_options = twin_test::robot_app(config, args.get("--name", "real"), args.get("--bind", "0.0.0.0"), port);
  app_options.executor_threads = 4;  // 0 이면 앞 콜백이 끝나야 E-STOP 이 처리된다
  app_options.artifacts_directory = args.get("--artifacts", "artifacts");
  srf_engine::Context context(std::move(app_options));
  twin_test::EngineOptions options;
  options.robot_description = twin_test::read_robot_urdf(config);
  options.maps_directory = context.artifacts_directory() + "/maps";

  opencr_srf::OpenCrHardware opencr(options.wheel_radius, options.wheel_separation, opencr_port, 115200, 0.02, 0.5, -1.0, -1.0, 7.8);  // 바퀴 부호는 recycling-ws 와 같다
  lds03_srf::Lds03Hardware lidar(lidar_port);
  std::unique_ptr<realsense_srf::RealSenseBaseHardware> camera;
#ifdef TWIN_TEST_HAS_REALSENSE
  realsense_srf::RealSenseHardware::Options stream;
  stream.width = stream.color_width = 424, stream.height = stream.color_height = 240, stream.fps = 30, stream.depth_decimation = 1;  // multi-control-ws 의 configs/realsense.yaml 과 같다
  stream.serial = args.get("--serial", "");
  camera = std::make_unique<realsense_srf::RealSenseHardware>(stream);
#else
  std::fprintf(stderr, "[real] RealSense 없이 빌드됨 (librealsense2): twin-meter 가 세상을 못 만든다\n");
#endif
  twin_test::Engine engine(context, opencr, lidar, camera.get(), options);
  engine.start();
  std::printf("[real] 0.0.0.0:%d\n", port);
  std::fflush(stdout);
  while (!g_stop) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  engine.stop();
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config")) {
    std::fprintf(stderr, "usage: real --config configs/app.yaml [--name real] [--port 9000] [--bind 0.0.0.0] [--artifacts artifacts] [--opencr /dev/opencr] [--lidar PORT] [--serial REALSENSE]\n");
    return args.help() ? 0 : 2;
  }
  std::signal(SIGINT, [](int) { g_stop = true; }), std::signal(SIGTERM, [](int) { g_stop = true; });
  try {
    return run(args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[real] %s\n", error.what());
    return 1;
  }
}
