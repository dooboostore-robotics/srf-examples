// 실기 app: 진짜 장치 (OpenCR · RealSense) 를 열어 시뮬과 같은 Engine 에 넣는다 (./run-real.sh)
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
#include "opencr_srf/hardware/opencr_hardware.hpp"
#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#ifdef MANIPULATOR_HAS_REALSENSE
#include "realsense_srf/hardware/realsense_hardware.hpp"
#endif
#include "srf_engine/util/args.hpp"

namespace {
std::atomic<bool> g_stop{false};

int run(const srf_engine::Args& args) {
  const std::string config_file = args.get("--config", "");
  const auto config = srf_engine::AppConfig::load(config_file);
  const std::string opencr_port = args.get("--opencr", "/dev/opencr");
  const int port = args.get("--port", 9000);
  auto app_options = manipulator::app_options(config, args.get("--name", "real"), args.get("--bind", "0.0.0.0"), port);
  app_options.executor_threads = 4;  // 0 이면 앞 콜백이 끝나야 E-STOP 이 처리된다
  app_options.artifacts_directory = args.get("--artifacts", "artifacts");
  srf_engine::Context context(std::move(app_options));
  auto options = manipulator::engine_options(config, config_file, "manipulation_real");
  options.gripper_mask = options.configs_directory + "/real_realsense_gripper_ignore_mask.json";

  opencr_srf::OpenCrHardware opencr(0.033, 0.287, opencr_port, 115200, 0.02, 0.5, -1.0, -1.0, 7.8);  // 바퀴 값은 안 쓰인다 (펌웨어가 요구한다)
  std::unique_ptr<realsense_srf::RealSenseBaseHardware> camera;
#ifdef MANIPULATOR_HAS_REALSENSE
  realsense_srf::RealSenseHardware::Options stream;
  stream.width = stream.color_width = 424, stream.height = stream.color_height = 240, stream.fps = 30, stream.depth_decimation = 1;
  stream.serial = args.get("--serial", "");
  camera = std::make_unique<realsense_srf::RealSenseHardware>(stream);
#else
  std::fprintf(stderr, "[real] RealSense 없이 빌드됨 (librealsense2): 계획기가 물체를 모른다\n");
#endif
  manipulator::Engine engine(context, opencr, camera.get(), options);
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
    std::fprintf(stderr, "usage: real --config configs/app.yaml [--name real] [--port 9000] [--bind 0.0.0.0] [--artifacts artifacts] [--opencr /dev/opencr] [--serial REALSENSE]\n");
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
