// The app on the robot: the two real OpenCR boards, the LDS-03 lidar and the RealSense D435. Nothing moves until the service "stand"
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <thread>

#include "engine/app.hpp"
#include "engine/engine.hpp"
#include "engine/hardware/opencr_leg_board.hpp"
#include "lds03_srf/hardware/lds03_hardware.hpp"
#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#ifdef CHAMELEON_HAS_REALSENSE
#include "realsense_srf/hardware/realsense_hardware.hpp"
#endif
#include "srf_engine/util/args.hpp"

namespace {
std::atomic<bool> g_stop{false};

int run(const srf_engine::Args& args) {
  const auto config = srf_engine::AppConfig::load(args.get("--config", ""));
  const int port = args.get("--port", 9000);
  auto app_options = chameleon::app_options(config, args.get("--name", "chameleon"), args.get("--bind", "0.0.0.0"), port);
  app_options.executor_threads = 4;  // with 0 the E-STOP waits for the callback before it
  app_options.artifacts_directory = args.get("--artifacts", "artifacts");
  srf_engine::Context context(std::move(app_options));
  chameleon::EngineOptions options;
  options.robot_description = chameleon::read_urdf(config);

  chameleon::OpenCrLegBoard left("left", {"FL", "RL"}, args.get("--left", "/dev/opencr_left")), right("right", {"FR", "RR"}, args.get("--right", "/dev/opencr_right"));
  lds03_srf::Lds03Hardware lidar(args.get("--lidar", ""));  // empty: finds it
  std::unique_ptr<realsense_srf::RealSenseBaseHardware> camera;
#ifdef CHAMELEON_HAS_REALSENSE
  realsense_srf::RealSenseHardware::Options stream;
  stream.width = stream.color_width = 424, stream.height = stream.color_height = 240, stream.fps = 30, stream.depth_decimation = 1;  // as the other examples
  stream.serial = args.get("--serial", "");
  camera = std::make_unique<realsense_srf::RealSenseHardware>(stream);
#else
  std::fprintf(stderr, "[chameleon] built without RealSense (librealsense2): no camera, no 3D map\n");
#endif
  options.maps_directory = context.artifacts_directory() + "/maps";
  options.policy_folder = chameleon::policy_folder(config, args.get("--config", ""));
  chameleon::Engine engine(context, left, right, lidar, camera.get(), options);
  engine.start();
  std::printf("[chameleon] 0.0.0.0:%d\n", port);
  std::fflush(stdout);
  while (!g_stop) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  engine.stop();
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config")) {
    std::fprintf(stderr, "usage: chameleon_real --config configs/app.yaml [--name chameleon] [--port 9000] [--bind 0.0.0.0] [--artifacts artifacts] [--left /dev/opencr_left] [--right /dev/opencr_right] [--lidar PORT] [--serial REALSENSE]\n");
    return args.help() ? 0 : 2;
  }
  std::signal(SIGINT, [](int) { g_stop = true; }), std::signal(SIGTERM, [](int) { g_stop = true; });
  try {
    return run(args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[chameleon] %s\n", error.what());
    return 1;
  }
}
