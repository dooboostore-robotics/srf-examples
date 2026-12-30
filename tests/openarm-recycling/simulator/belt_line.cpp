#include "belt_line.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "obstacle_map.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/runner.hpp"

namespace openarm_recycling {

namespace {
LineWorld placed(LineWorld world, const srf_engine::Json& line) {
  world.raise_robots(line["raise"].as_double()), world.widen_belt(line["wide"].as_double());
  return world;
}

std::vector<std::string> names(const srf_simulator::WorldConfig& world) {
  std::vector<std::string> out;
  for (const auto& robot : world.robots) out.push_back(robot.object.name);
  return out;
}
}  // namespace

BeltLine::BeltLine(const srf_engine::AppConfig& config, const BeltLineOptions& options)
    : config_(config),
      line_(config.config("line").value()),
      arms_(config.config("arms").value()),
      paths_(srf_simulator::with_simulator_package(config.paths())),
      settings_(placed(LineWorld(options.world_file, options.layout, paths_), line_)),
      world_(settings_.config(), srf_simulator::robots::make_robot),
      simulator_(world_),
      feeder_(line_, paths_, options.seed),
      bins_(LineBin::all(line_, names(settings_.config()))),
      counter_(bins_),
      watch_(settings_.belt_speed()),
      known_(line_["belt"]["top"].as_double()),
      detector_(options.detector),
      policy_(options.policy),
      least_score_(options.least_score) {
  if (!options.record.empty()) recorder_ = std::make_unique<LineRecorder>(options.record);
  const std::string urdf = openarm::text_of(arms_, "urdf", config.packages());
  check_ = std::make_unique<const openarm::ArmCheck>(arms_, config.packages());
  for (const auto& robot : settings().robots) {
    srf_engine::Context::Options app;
    app.name = app.network.name = robot.object.name;
    app.packages = config.packages();
    app.network.host = options.host;
    app.network.port = static_cast<std::uint16_t>(options.port + static_cast<int>(robots_.size()));
    app.network.announce = options.host != "127.0.0.1";  // 밖에서 못 붙는 문은 밖에 알리지 않는다
    config.add_network(app.network);
    app.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
    robots_.push_back(std::make_unique<RobotStation>(simulator_, dynamic_cast<srf_simulator::robots::ArmRobot&>(*world_.find(robot.object.name)), arms_, urdf, *check_, std::move(app)));
  }
  simulator_.runner().add_listener([this](srf_simulator::World& world) {
    feeder_.update(world);
    counter_.update(world, feeder_.items());
    known_.update(world, feeder_.items());
    gap_.update(world);
    if (!policy_.empty()) truth_.update(world, feeder_.items());
    if (recorder_) recorder_->update(world, feeder_.items());
    const auto items = known_.items();
    watch_.update(world.time(), items, BeltWatch::touching(world, items));
    hands_.update(world.time(), items, HandWatch::touched(world, items));
  });
}

BeltLine::~BeltLine() { stop(); }  // 노드들보다 먼저

void BeltLine::stop() {
  for (auto& picker : pickers_) picker->stop();
  for (auto& detected : detected_) detected->stop();  // 시뮬레이션에 묻는다: 그것보다 먼저
  simulator_.stop();
}

void BeltLine::set_speed(double speed) { simulator_.runner().set_speed(speed); }

Belt BeltLine::belt() const { return {settings_.belt_speed(), line_["belt"]["top"].as_double(), line_["belt"]["rail"].as_double(), line_["belt"]["half"].as_double()}; }

void BeltLine::pick() {
  simulator_.runner().step_once();  // 물리의 모델은 첫 걸음에 생긴다: 장애물 지도가 거기서 나온다
  std::vector<std::string> fingers;  // 물건의 grip_stiffness 가 듣는 몸
  const auto* model = world_.physics()->model();
  for (int body = 1; body < model->nbody; ++body)
    if (const char* name = mj_id2name(model, mjOBJ_BODY, body); name != nullptr && std::string(name).ends_with("_finger")) fingers.emplace_back(name);
  for (const auto& finger : fingers) world_.physics()->add_grip_body(finger);
  std::map<std::string, std::map<std::string, std::vector<Bin>>> bins;  // 로봇 → 팔 → 통
  for (const auto& bin : bins_) {
    const auto* body = world_.find(bin.name);
    if (body == nullptr) throw std::runtime_error("the world has no bin named " + bin.name);
    if (!bin.arm.empty()) bins[bin.robot][bin.arm].push_back({bin.name, bin.kinds, body->pose.x, body->pose.y, bin.top, bin.inside});
  }
  for (const auto& robot : robots_) {
    const auto& at = robot->body().pose;
    const auto& config = *std::find_if(settings().robots.begin(), settings().robots.end(), [&](const auto& one) { return one.object.name == robot->body().name; });
    ItemSource* seen = &known_;
    if (!detector_.empty()) {
      if (!figure_) figure_ = std::make_unique<const RobotFigure>(config.object.urdf, config.object.packages);
      DetectedItems::Settings look{detector_, least_score_, {}};
      if (const auto& light = settings().lighting; light.key) look.light.key = static_cast<float>(*light.key);
      if (const auto& light = settings().lighting; light.fill) look.light.fill = static_cast<float>(*light.fill);
      detected_.push_back(std::make_unique<DetectedItems>(simulator_, robots_, *robot, *figure_, LinkCamera(line_["cameras"]["chest"]), known_, look, detected_.empty() ? nullptr : detected_.back().get()));  // 로봇은 벨트가 가는 차례로 적혀 있다
      detected_.back()->start();
      seen = detected_.back().get();
    }
    std::map<std::string, double> gains;
    for (const auto& [joint, motor] : config.arm.value().joints) gains[joint] = motor.gain;
    pickers_.push_back(std::make_unique<RobotPicker>(robot->context(), arms_, config_.packages(), *check_, srf_engine::msgs::Transform{{at.x, at.y, robot->body().z}, srf_engine::math::from_yaw(at.theta)}, obstacle_map(world_, at), robot->body().joint_positions(), belt(), bins[robot->body().name], *seen, gains, line_["middle"].as_double(), RobotPicker::Policy{policy_, &truth_}));
    pickers_.back()->start();
  }
}

std::string BeltLine::report() {
  std::string out = counter_.report(feeder_.items()) + watch_.report() + gap_.report() + hands_.report();
  for (const auto& detected : detected_) out += detected->report();
  return out;
}

void BeltLine::run(double seconds) {
  auto& runner = simulator_.runner();
  for (int i = 0; i < static_cast<int>(std::lround(seconds / runner.dt())); ++i) runner.step_once();
}

}  // namespace openarm_recycling
