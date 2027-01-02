// The app on the robot: the real OpenCR board and the real LDS-03 lidar
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <string>
#include <thread>

#include "engine/app.hpp"
#include "engine/engine.hpp"
#include "lds03_srf/hardware/lds03_hardware.hpp"
#include "opencr_srf/hardware/opencr_hardware.hpp"
#include "srf_engine/util/args.hpp"

namespace {
std::atomic<bool> g_stop{false};

int run(const srf_engine::Args& args) {
  const auto config = srf_engine::AppConfig::load(args.get("--config", ""));
  const int port = args.get("--port", 9000);
  auto app_options = my_app::app_options(config, args.get("--name", "my_app"), args.get("--bind", "0.0.0.0"), port);
  app_options.executor_threads = 4;  // with 0 the E-STOP waits for the callback before it
  app_options.artifacts_directory = args.get("--artifacts", "artifacts");
  srf_engine::Context context(std::move(app_options));
  my_app::EngineOptions options;
  options.robot_description = my_app::read_urdf(config);
  options.maps_directory = context.artifacts_directory() + "/maps";

  opencr_srf::OpenCrHardware opencr(options.wheel_radius, options.wheel_separation, args.get("--opencr", "/dev/opencr"), 115200, 0.02, 0.5, -1.0, -1.0);  // -1: the wheels of firmware/pak count the other way
  lds03_srf::Lds03Hardware lidar(args.get("--lidar", ""));  // empty: finds it
  my_app::Engine engine(context, opencr, lidar, options);
  engine.start();
  std::printf("[my_app] 0.0.0.0:%d\n", port);
  std::fflush(stdout);
  while (!g_stop) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  engine.stop();
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config")) {
    std::fprintf(stderr, "usage: my_app_real --config configs/app.yaml [--name my_app] [--port 9000] [--bind 0.0.0.0] [--artifacts artifacts] [--opencr /dev/opencr] [--lidar PORT]\n");
    return args.help() ? 0 : 2;
  }
  std::signal(SIGINT, [](int) { g_stop = true; }), std::signal(SIGTERM, [](int) { g_stop = true; });
  try {
    return run(args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[my_app] %s\n", error.what());
    return 1;
  }
}
