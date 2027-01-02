// One real robot: its OpenCR board and its lidar, connected to the control room. The name of the robot is the name of the computer (pak, pa23, sikpi)
#include <pthread.h>
#include <signal.h>
#include <unistd.h>

#include <cstdio>
#include <exception>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "engine/engine.hpp"
#include "lds03_srf/hardware/lds03_hardware.hpp"
#include "opencr_srf/hardware/opencr_hardware.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/keys.hpp"
#include "srf_engine/util/args.hpp"

namespace {
constexpr double kWheelRadius = 0.033, kWheelSeparation = 0.287;  // m, measured
constexpr double kMaxWheel = 7.8;                                 // rad/s
constexpr double kWheelDirection = -1.0;                          // the firmware of every robot (firmware/<name>) counts forward as negative. Wrong here = it drives backwards

std::string host_name() {
  char name[256]{};
  if (::gethostname(name, sizeof(name) - 1) != 0) throw std::runtime_error("cannot read the name of this computer: give --name");
  return name;
}

std::string text_of(const std::string& path) {
  std::ifstream file(path);
  std::stringstream text;
  text << file.rdbuf();
  if (!file || text.str().empty()) throw std::runtime_error("cannot read the URDF: " + path);
  return text.str();
}

int run(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config") || !args.value("--server")) {
    std::printf("usage: snake_formation_robot --config APP.yaml --server HOST:PORT [--name NAME] [--port 9000] [--artifacts DIR] [--opencr /dev/opencr] [--lidar DEVICE] [--security on|off]\n"
                "  --server     the control room (run-viz-web.sh, port 9100). Connected again whenever it comes back\n"
                "  --name       default: the name of this computer\n"
                "  --artifacts  maps are kept in DIR/<name>/maps\n"
                "  --lidar      default: the first one found\n");
    return args.help() ? 0 : 2;
  }
  const auto config = srf_engine::AppConfig::load(*args.value("--config"));
  srf_engine::Context::Options options;
  options.name = options.network.name = args.get("--name", host_name());
  options.artifacts_directory = args.get("--artifacts", std::string("artifacts"));
  options.packages = config.packages();
  options.network.host = "0.0.0.0";
  options.network.port = static_cast<std::uint16_t>(args.get("--port", 9000));
  options.network.fragment_threshold = 32 * 1024;  // slow Wi-Fi: a big map must not hold up the goals and the stop
  options.network.socket_send_buffer = 128 * 1024;
  options.executor_threads = 10;
  options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";  // driving by hand goes through twist_mux too
  options.network.servers.push_back(*args.value("--server"));
  config.add_network(options.network, srf_engine::net::security_argument(args));
  const std::string opencr_port = args.get("--opencr", std::string("/dev/opencr")), lidar_port = args.get("--lidar", std::string());
  if (!args.unknown().empty()) throw std::invalid_argument("unknown option: " + args.unknown().front());

  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &signals, nullptr);  // before any thread starts: sigwait takes them

  srf_engine::Context context(options);
  opencr_srf::OpenCrHardware opencr(kWheelRadius, kWheelSeparation, opencr_port, 115200, 0.02, 0.5, kWheelDirection, kWheelDirection, kMaxWheel);
  lds03_srf::Lds03Hardware lidar(lidar_port);
  snake_formation::Engine engine(context, opencr, lidar,
                                 {text_of(config.packages().at("snake_formation_description") + "/urdf/turtlebot3_waffle_pi.urdf"), context.artifacts_directory() + "/maps", kWheelRadius, kWheelSeparation});
  if (!engine.start()) throw std::runtime_error("the devices do not start");
  int signal = 0;
  sigwait(&signals, &signal);
  pthread_sigmask(SIG_UNBLOCK, &signals, nullptr);  // the second Ctrl+C does not wait
  engine.stop();
  context.shutdown();
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[robot] %s\n", error.what());
    return 1;
  }
}
