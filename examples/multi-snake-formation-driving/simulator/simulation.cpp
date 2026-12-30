#include "simulation.hpp"

#include <chrono>
#include <stdexcept>
#include <utility>

#include "srf_engine/msgs.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_simulator/runner.hpp"

namespace snake_formation {

namespace {
srf_simulator::WorldConfig world_of(const std::string& file, const srf_engine::AppConfig& config) {
  auto world = srf_simulator::WorldConfig::load(file, {config.packages(), config.base()});
  if (world.robots.empty()) throw std::runtime_error(file + ": no robots");
  return world;
}
}  // namespace

Simulation::Simulation(const SimulationOptions& options, const srf_engine::AppConfig& config, std::optional<bool> security)
    : config_(world_of(options.world, config)), world_(config_, options.noisy), simulator_(world_), speed_(options.speed) {
  const auto clock = std::make_shared<srf_engine::SimulatedTimeSource>();
  std::uint16_t port = options.port;
  for (const auto& robot : config_.robots) {
    srf_engine::Context::Options app;
    app.name = app.network.name = robot.name;
    app.time_source = clock;
    app.artifacts_directory = options.artifacts;
    app.packages = config.packages();
    app.network.host = "0.0.0.0";
    app.network.port = port++;
    app.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";  // 밖에서 온 조종도 twist_mux 를 거친다
    if (!options.server.empty()) app.network.servers.push_back(options.server);
    config.add_network(app.network, security);
    robots_.push_back(std::make_unique<Turtlebot>(simulator_, world_, robot, app));
  }

  scene_.view_distance = 9.0;  // m: 방이 한눈에
  scene_.edits.move = [this](int id, double x, double y) {
    simulator_.runner().post([this, id, x, y](srf_simulator::World&) { world_.move(id, x, y); });
  };
  scene_.edits.liftable = [](int) { return false; };
  // 창 없이 옮기기 (시험): {"object": 이름, "x": m, "y": m}
  node().subscribe<srf_engine::msgs::String>("sim/move", [this](const srf_engine::msgs::String& message) {
    const auto to = srf_engine::Json::parse(message.data);
    if (!to) return;
    const srf_engine::Json& at = *to;
    simulator_.runner().post([this, name = at["object"].as_string(), x = at["x"].as_double(), y = at["y"].as_double()](srf_simulator::World&) { world_.move(world_.id_of(name), x, y); });
  });
  simulator_.runner().add_listener([this](srf_simulator::World&) { step(); });
}

Simulation::~Simulation() {
  for (auto& robot : robots_) robot->stop();
  simulator_.stop();
}

void Simulation::start() {
  simulator_.start();
  simulator_.runner().set_speed(speed_);
  for (auto& robot : robots_)
    if (!robot->start()) throw std::runtime_error(robot->body().name + ": the devices do not start");
}

void Simulation::step() {
  if (++steps_ % 10 == 0)
    for (auto& robot : robots_) robot->tell_truth();
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  if (wall < scene_.next_wall) return;  // 배속을 올려도 화면은 60 Hz
  scene_.next_wall = wall + 1.0 / 60.0;
  draw();
}

void Simulation::draw() {
  std::vector<srf_simulator::render::Instance> instances;
  world_.draw(instances);
  std::vector<srf_simulator::SharedScene::Label> labels;
  for (const auto& robot : robots_) labels.push_back({{robot->body().pose.x, robot->body().pose.y, robot->body().z + 0.45}, robot->body().name});
  std::lock_guard<std::mutex> lock(scene_.mutex);
  scene_.instances = std::move(instances);
  scene_.labels = std::move(labels);
}

}  // namespace snake_formation
