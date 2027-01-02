// 드론 한 대의 프로그램: 드론에 실린 컴퓨터에서 돈다. 장치를 열고 시뮬레이터와 같은 Engine 에 넣는다
//   비행 컨트롤러 · 배터리 = PX4 (MAVLink). LED 모듈은 아직 드라이버가 없다: 관제 화면에 '모름' 으로 나온다
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <thread>

#include "engine/engine.hpp"
#include "real/drone_config.hpp"
#include "real/hardware/mavlink/mavlink_flight_hardware.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/util/args.hpp"

namespace {
std::atomic<bool> g_stop{false};
}

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--fly"});
  const std::string name = args.get("--name", ""), config = args.get("--config", ""), drone = args.get("--drone", "");
  const int port = args.get("--autopilot", 14540);
  const bool fly = args.flag("--fly");
  if (args.help() || name.empty() || config.empty() || drone.empty() || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: swarm_drone --name drone07 --config secrets/squad1.yaml --drone configs/drone.yaml [--autopilot 14540] [--fly]\n  --autopilot  the UDP port on which the flight controller (PX4) talks to this program\n  --fly        may arm the motors when the leader sends it up. Without it the drone only reports\n");
    return args.help() ? 0 : 2;
  }
  std::signal(SIGINT, [](int) { g_stop = true; }), std::signal(SIGTERM, [](int) { g_stop = true; });
  try {
    const auto settings = swarm::DroneConfig::load(drone);
    srf_engine::Context::Options options;
    options.name = options.network.name = name;
    options.network.announce = false;
    options.network.trust_known_apps = true;  // 내가 붙은 조장 (과 그 조장이 알려 준 예비 조장) 의 말을 듣는다
    srf_engine::AppConfig::load(config).add_network(options.network);
    srf_engine::App app(nullptr, options);
    swarm::MavlinkFlightHardware flight({.port = static_cast<std::uint16_t>(port), .origin = settings.origin, .allow_flight = fly, .say = [&name](const std::string& text) { std::printf("[%s] %s\n", name.c_str(), text.c_str()), std::fflush(stdout); }});
    swarm::MavlinkBatteryHardware battery(flight);
    {
      swarm::Engine engine(app.context(), flight, nullptr, &battery, settings.top_speed, swarm::read_urdf(SWARM_URDF));
      std::printf("[%s] autopilot on udp %d%s\n", name.c_str(), port, fly ? "" : ", will not fly (--fly)");
      std::fflush(stdout);
      while (!g_stop) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    app.shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[drone] %s\n", error.what());
    return 1;
  }
}
