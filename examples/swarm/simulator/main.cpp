// 시뮬레이터: 드론마다 App 하나 (실물 떼처럼). 앞쪽 반은 --squad1, 뒤쪽 반은 --squad2 의 설정으로 자기 조장에게 붙는다
//   --report FILE  0.1 초마다 참값: 가장 가까운 두 드론의 거리, 조장마다 드론 수, 조장을 잃은 드론 수, 갈 자리까지의 오차
//   --devices FILE  드론에 다는 장치의 성질 (GPS 오차 · 바람 · 배터리 · 고장 난 LED: configs/simulator_devices.yaml)
//   --autopilots   드론의 프로그램을 여기서 켜지 않는다. 시뮬 비행 컨트롤러가 MAVLink 로 말하고 (udp 14540 부터), 드론 프로그램 (run-real.sh) 이 밖에서 몬다
//   --film FILE    ffmpeg 로 영상 (1280 × 720, 25 장/초)
#include <QApplication>

#include <pthread.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "engine/engine.hpp"
#include "real/drone_config.hpp"
#include "simulator/hardware/mavlink_autopilot.hpp"
#include "simulator/hardware/simulated_battery_hardware.hpp"
#include "simulator/hardware/simulated_flight_hardware.hpp"
#include "simulator/hardware/simulated_light_hardware.hpp"
#include "simulator/world/swarm_world.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_simulator/scene/shared_scene.hpp"
#include "srf_simulator/simulator.hpp"

namespace {
using srf_simulator::robots::FlyingRobot;
namespace render = srf_simulator::render;

struct Drone {
  FlyingRobot* body = nullptr;
  std::unique_ptr<swarm::SimulatedBatteryHardware> battery;
  std::unique_ptr<swarm::SimulatedFlightHardware> flight;
  std::unique_ptr<swarm::SimulatedLightHardware> light;
  std::unique_ptr<srf_engine::App> app;
  std::unique_ptr<swarm::Engine> engine;               // 둘 중 하나: 드론의 프로그램을 여기서
  std::unique_ptr<swarm::MavlinkAutopilot> autopilot;  // 또는 밖의 프로그램이 모는 비행 컨트롤러
};

struct Devices {  // configs/simulator_devices.yaml
  swarm::Outdoors outdoors;
  double minutes = 14.0;
  std::vector<double> charge{1.0, 1.0};
  std::set<std::string> broken_lights;
  unsigned seed = 1;
  static Devices load(const std::string& path) {
    Devices out;
    const auto file = srf_engine::load_config_file(path, {});
    file.only({"gps", "wind", "battery", "broken_lights", "seed"});
    const auto gps = file.map("gps"), wind = file.map("wind"), battery = file.map("battery");
    gps.only({"drift", "drift_time", "noise"}), wind.only({"gust", "gust_time"}), battery.only({"minutes", "charge"});
    const auto positive = [](const srf_engine::ConfigNode& node, const char* key, double fallback) {
      const double value = node.number(key).value_or(fallback);
      if (value <= 0.0) node.fail(key, std::string("must be above 0"));
      return value;
    };
    out.outdoors = {gps.number("drift").value_or(0.0), positive(gps, "drift_time", 30.0), gps.number("noise").value_or(0.0), wind.number("gust").value_or(0.0), positive(wind, "gust_time", 2.0)};
    out.minutes = positive(battery, "minutes", 14.0);
    out.charge = battery.numbers("charge", 2).value_or(out.charge);
    for (const auto& name : file.value()["broken_lights"].as_array()) out.broken_lights.insert(name.as_string());
    out.seed = static_cast<unsigned>(file.number("seed").value_or(1.0));
    return out;
  }
};

render::Camera camera(double x, double y, double z, double pitch) {  // 북 (+y) 을 본다
  render::Camera out;
  out.width = 1280, out.height = 720, out.far = 120.0;
  out.set_fov(1.05);
  out.world_from_optical = render::Pose::rpy({x, y, z}, {-M_PI / 2.0 - pitch, 0.0, 0.0});
  return out;
}

int run(int argc, char** argv, const srf_engine::Args& args) {
  const bool headless = args.flag("--headless");
  sigset_t stop;
  sigemptyset(&stop), sigaddset(&stop, SIGINT), sigaddset(&stop, SIGTERM);
  if (headless) pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // 스레드를 만들기 전에: 아래 sigwait 가 받는다
  std::unique_ptr<QApplication> application;
  if (!headless) application = std::make_unique<QApplication>(argc, argv);

  const auto config = srf_engine::AppConfig::load(std::filesystem::absolute(args.get("--config", "")).string());
  const srf_engine::AppConfig squads[] = {srf_engine::AppConfig::load(args.get("--squad1", "")), srf_engine::AppConfig::load(args.get("--squad2", ""))};
  const auto world_config = srf_simulator::WorldConfig::load(args.get("--world", ""), srf_simulator::with_simulator_package(config.paths()));
  // 만든 차례의 반대로 사라진다: 월드, 드론 (App), 시뮬레이터
  swarm::SwarmWorld world(world_config, [](const srf_simulator::RobotConfig& robot) { return std::make_unique<FlyingRobot>(robot); });
  world.draw_with(std::make_shared<render::RobotMesh>(*srf_engine::resolve_package_uri(config.packages(), "package://swarm_description/urdf/drone.urdf"), config.packages()));
  Devices devices = Devices::load(args.get("--devices", ""));
  srf_engine::Random random(devices.seed);
  const bool autopilots = args.flag("--autopilots");
  const auto settings = swarm::DroneConfig::load(args.get("--drone", ""));
  const std::string urdf = swarm::read_urdf(SWARM_URDF);
  std::vector<Drone> drones;
  for (std::size_t i = 0; i < world_config.robots.size(); ++i) {
    const auto& name = world_config.robots[i].name;
    Drone drone;
    drone.body = &dynamic_cast<FlyingRobot&>(*world.find(name));
    drone.battery = std::make_unique<swarm::SimulatedBatteryHardware>(devices.minutes, random.uniform(devices.charge[0], devices.charge[1]));
    drone.flight = std::make_unique<swarm::SimulatedFlightHardware>(*drone.body, *drone.battery, devices.outdoors, random.next_seed());
    drone.light = std::make_unique<swarm::SimulatedLightHardware>(devices.broken_lights.erase(name) != 0);
    srf_engine::Context::Options options;
    options.name = options.network.name = name;
    options.network.announce = false;
    options.network.trust_known_apps = true;  // 내가 붙은 조장 (과 그 조장이 알려 준 예비 조장) 의 말을 듣는다
    options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
    if (!autopilots) squads[i * 2 / world_config.robots.size()].add_network(options.network);
    drone.app = std::make_unique<srf_engine::App>(nullptr, options);  // autopilots: 시계만 쓰는 빈 App
    if (autopilots) {
      drone.battery->start(), drone.flight->start(), drone.light->start();
      drone.autopilot = std::make_unique<swarm::MavlinkAutopilot>(*drone.flight, *drone.battery, settings.origin, static_cast<std::uint16_t>(14540 + i), static_cast<std::uint8_t>(i + 1));
    } else {
      drone.engine = std::make_unique<swarm::Engine>(drone.app->context(), *drone.flight, drone.light.get(), drone.battery.get(), settings.top_speed, urdf);
    }
    world.draw(*drone.body, *drone.light);
    drones.push_back(std::move(drone));
  }
  if (!devices.broken_lights.empty()) throw std::runtime_error("broken_lights: no such drone: " + *devices.broken_lights.begin());
  if (drones.empty()) throw std::runtime_error("the world has no drones");

  srf_simulator::Simulator simulator(world);
  for (auto& drone : drones) simulator.add_robot(*drone.body, *drone.app);
  srf_simulator::SharedScene scene;
  const std::string film = args.get("--film", "");
  std::FILE* report = nullptr;
  if (const std::string file = args.get("--report", ""); !file.empty()) {
    if ((report = std::fopen(file.c_str(), "w")) == nullptr) throw std::runtime_error("cannot write " + file);
    std::fprintf(report, "wall,nearest,leader1,leader2,lost,error_mean,error_max\n");
  }
  double next_report = 0.0;
  simulator.runner().add_listener([&](srf_simulator::World&) {  // 시뮬레이션 스레드
    const double wall = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    if (report != nullptr && wall >= next_report) {
      next_report = wall + 0.1;
      double nearest = 1e9, sum = 0.0, most = 0.0;
      std::map<std::string, int> squad;
      int lost = 0;
      for (std::size_t i = 0; i < drones.size(); ++i) {
        const auto& a = *drones[i].body;
        for (std::size_t j = 0; j < i; ++j) {
          const auto& b = *drones[j].body;
          nearest = std::min(nearest, std::sqrt(std::pow(a.pose.x - b.pose.x, 2) + std::pow(a.pose.y - b.pose.y, 2) + std::pow(a.z - b.z, 2)));
        }
        if (!drones[i].engine) continue;  // 밖의 프로그램이 안다
        const auto& member = drones[i].engine->member();
        if (member.lost()) ++lost;
        else ++squad[member.leader()];
        sum += member.error(), most = std::max(most, member.error());
      }
      std::fprintf(report, "%.2f,%.3f,%d,%d,%d,%.3f,%.3f\n", wall, nearest, squad["leader1"], squad["leader2"], lost, sum / static_cast<double>(drones.size()), most);
      std::fflush(report);
    }
    if ((headless && film.empty()) || wall < scene.next_wall) return;
    scene.next_wall = wall + (film.empty() ? 1.0 / 60.0 : 1.0 / 25.0);
    std::vector<render::Instance> instances;
    world.add_render_instances(instances, true);
    const std::lock_guard<std::mutex> lock(scene.mutex);
    scene.instances = std::move(instances);
  });
  scene.view_distance = 16.0;
  const auto& light = world_config.lighting;  // 밤
  const auto dim = [](const auto& from, render::Color& to) { if (from) to = {static_cast<float>((*from)[0]), static_cast<float>((*from)[1]), static_cast<float>((*from)[2])}; };
  scene.lighting.key = static_cast<float>(light.key.value_or(0.5)), scene.lighting.fill = static_cast<float>(light.fill.value_or(0.15));
  dim(light.sky, scene.lighting.sky), dim(light.ground, scene.lighting.ground), dim(light.background, scene.lighting.background);

  std::atomic<bool> filming{!film.empty()};
  std::thread film_thread;
  if (filming) {
    film_thread = std::thread([&] {
      const std::string command = "ffmpeg -loglevel error -y -f rawvideo -pix_fmt rgb24 -s 1280x720 -r 25 -i - -pix_fmt yuv420p -crf 20 '" + film + "'";
      std::FILE* pipe = popen(command.c_str(), "w");
      if (pipe == nullptr) return;
      auto view = camera(0.0, -17.0, 3.6, -0.06);
      render::RenderOptions options;
      options.threads = 6, options.vignette = 0.0F;
      render::Frame frame;
      auto next = std::chrono::steady_clock::now();
      while (filming) {
        std::vector<render::Instance> instances;
        {
          const std::lock_guard<std::mutex> lock(scene.mutex);
          instances = scene.instances;
        }
        render::render(view, instances, scene.lighting, frame, options);
        next += std::chrono::milliseconds(40);
        do std::fwrite(frame.rgb.data(), 1, frame.rgb.size(), pipe);  // 늦으면 같은 장을 되풀이해 실제 빠르기를 지킨다
        while (std::chrono::steady_clock::now() > next + std::chrono::milliseconds(40) && (next += std::chrono::milliseconds(40), true));
        std::this_thread::sleep_until(next);
      }
      pclose(pipe);
    });
  }
  simulator.start();
  std::printf("[simulator] %zu drones\n", drones.size());
  std::fflush(stdout);

  if (headless) {
    int signal = 0;
    sigwait(&stop, &signal);
  } else {
    srf_engine::Node ui(drones.front().app->context(), "sim_ui");
    srf_simulator::SceneWindow window(scene, simulator.snapshots(), ui, "teleop_not_used", nullptr, [&](double speed) { simulator.runner().set_speed(speed); }, 1.0);
    window.setWindowTitle(QStringLiteral("swarm simulator"));
    window.set_simulation(&simulator.host());
    window.resize(1280, 800);
    window.show();
    {
      const std::lock_guard<std::mutex> lock(scene.mutex);
      scene.look = srf_simulator::SharedScene::Look{{0.0, 0.0, 3.0}, 16.0, 1.5708, 0.15};
    }
    QApplication::exec();
  }
  filming = false;
  if (film_thread.joinable()) film_thread.join();
  simulator.stop();
  for (auto& drone : drones) drone.autopilot.reset(), drone.engine.reset();
  for (auto& drone : drones) drone.app->shutdown();
  if (report != nullptr) std::fclose(report);
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--headless", "--autopilots"});
  if (args.help() || !args.value("--config") || !args.value("--world") || !args.value("--devices") || !args.value("--drone") || !args.value("--squad1") || !args.value("--squad2")) {
    std::fprintf(stderr, "usage: swarm_simulator --config configs/simulator.yaml --world configs/simulator/worlds/night.yaml --squad1 secrets/squad1.yaml --squad2 secrets/squad2.yaml --devices configs/simulator_devices.yaml --drone configs/drone.yaml [--autopilots] [--report FILE] [--film FILE] [--headless]\n");
    return args.help() ? 0 : 2;
  }
  try {
    return run(argc, argv, args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[simulator] %s\n", error.what());
    return 1;
  }
}
