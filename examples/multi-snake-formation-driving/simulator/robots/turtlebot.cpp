#include "robots/turtlebot.hpp"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>

#include "srf_engine/msgs.hpp"

namespace snake_formation {

namespace {
std::string text_of(const std::string& path) {
  std::ifstream file(path);
  std::stringstream text;
  text << file.rdbuf();
  if (!file || text.str().empty()) throw std::runtime_error("cannot read the URDF: " + path);
  return text.str();
}

// 잡음은 월드의 몸이 낸다: 장치에서 또 넣지 않는다
opencr_srf::simulator::SimulatedOpenCrOptions still_opencr() { return {false, 42U, {}}; }
lds03_srf::simulator::SimulatedLdsOptions still_lidar() {
  lds03_srf::simulator::SimulatedLdsOptions options;
  options.noisy = false;
  return options;
}

// 장치는 노드가 쓰기 전에 몸에 붙어 있어야 한다
EngineOptions attach(srf_simulator::Simulator& simulator, srf_simulator::robots::WheeledRobot& body, srf_engine::App& app, opencr_srf::simulator::SimulatedOpenCrHardware& opencr,
                     lds03_srf::simulator::SimulatedLdsHardware& lidar, const srf_simulator::RobotConfig& config) {
  auto& slot = simulator.add_robot(body, app);
  simulator.add_plugin(opencr, slot);
  simulator.add_plugin(lidar, slot);
  return {text_of(config.object.urdf), app.context().artifacts_directory() + "/maps", config.drive->wheel_radius, config.drive->wheel_separation};
}
}  // namespace

Turtlebot::Turtlebot(srf_simulator::Simulator& simulator, LabWorld& world, const srf_simulator::RobotConfig& config, const srf_engine::Context::Options& options)
    : body_(world.turtlebot(config.name)),
      app_(nullptr, options),
      opencr_(still_opencr()),
      lidar_(still_lidar()),
      node_(app_.context(), "simulator"),
      engine_(app_.context(), opencr_, lidar_, attach(simulator, body_, app_, opencr_, lidar_, config)) {
  world.draw_as(body_, std::make_shared<srf_simulator::render::RobotMesh>(text_of(config.object.urdf), std::filesystem::path(config.object.urdf).parent_path().string()));
}

void Turtlebot::stop() {
  engine_.stop();
  app_.shutdown();
}

void Turtlebot::tell_truth() {
  char text[160];
  std::snprintf(text, sizeof(text), R"({"robot":{"x":%.4f,"y":%.4f,"yaw":%.5f}})", body_.pose.x, body_.pose.y, body_.pose.theta);
  node_.publish("sim/truth", srf_engine::msgs::String{text});
}

}  // namespace snake_formation
