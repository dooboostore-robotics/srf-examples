#include "simulator/simulation.hpp"

#include <mujoco/mujoco.h>

#include <filesystem>
#include <stdexcept>
#include <utility>

#include "engine/app.hpp"
#include "srf/bag/recorder.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/runner.hpp"

namespace manipulator::sim {

Simulation::Simulation(SimulationOptions o) {
  const auto config = srf_engine::AppConfig::load(o.config);
  const auto paths = srf_simulator::with_simulator_package(config.paths());
  if (o.world.empty()) o.world = (std::filesystem::path(o.config).parent_path() / "simulator/worlds/bench.yaml").string();
  auto world = srf_simulator::WorldConfig::load(o.world, paths);
  if (world.robots.size() != 1 || !world.robots.front().arm) throw std::runtime_error(o.world + ": robots 에 팔이 하나 있어야 한다");
  if (o.world_seed) world.seed = srf_simulator::Seed{*o.world_seed};
  const auto& robot = world.robots.front();
  if (o.physics) (void)world.apply(*o.physics);
  world_ = std::make_unique<BenchWorld>(world, [&o](const srf_simulator::RobotConfig& robot) { return std::make_unique<srf_simulator::robots::ArmRobot>(robot, o.noisy, o.seed); });
  arm_ = &dynamic_cast<srf_simulator::robots::ArmRobot&>(*world_->find(robot.name));
  arm_->set_manual_arm(false);  // 처음부터 제어기의 명령을 듣는다

  auto app = app_options(config, o.name.empty() ? robot.name : o.name, o.host, o.port);
  if (o.host.empty()) app.network = {};
  app.artifacts_directory = o.artifacts;
  app.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Extensions extensions;
  if (!o.record.empty()) {
    srf::bag::RecorderOptions bag;
    bag.path = o.record, bag.topics = {"joint_states", "arm_joint_command", "arm/torque_state"}, bag.quiet = true;
    extensions.push_back(std::make_unique<srf::bag::Recorder>(bag));
  }
  app_ = std::make_unique<srf_engine::App>(nullptr, app, std::move(extensions));

  auto engine = engine_options(config, o.config, "manipulation_simulator");
  engine.gripper_mask = engine.configs_directory + "/sim_realsense_gripper_ignore_mask.json";
  const std::string urdf_dir = *srf_engine::resolve_package_uri(paths.packages, "package://manipulator_description/urdf");
  auto mesh = std::make_shared<srf_simulator::render::RobotMesh>(engine.robot_description, urdf_dir);
  mesh->hide_link("end_effector_link");  // URDF 표시용 상자 (실물에는 없다)
  world_->draw(*arm_, std::move(mesh));

  simulator_ = std::make_unique<srf_simulator::Simulator>(*world_);
  auto& slot = simulator_->add_robot(*arm_, *app_);
  opencr_ = std::make_unique<opencr_srf::simulator::SimulatedOpenCrHardware>(opencr_srf::simulator::SimulatedOpenCrOptions{o.noisy, o.seed, {}});
  simulator_->add_plugin(*opencr_, slot);
  if (o.camera) {
    realsense_srf::simulator::SimulatedRealSenseOptions wrist;
    wrist.serial = robot.name;
    wrist.urdf_text = engine.robot_description, wrist.urdf_dir = urdf_dir;
    wrist.hidden_links = {"end_effector_link"};
    wrist.noisy = o.noisy, wrist.seed = o.seed;
    camera_ = std::make_unique<realsense_srf::simulator::SimulatedRealSenseHardware>(wrist);
    simulator_->add_plugin(*camera_, slot);
  }
  simulator_->runner().add_listener([this](srf_simulator::World&) { watch_contacts(); });
  engine_ = std::make_unique<Engine>(app_->context(), *opencr_, camera_.get(), engine);
}

Simulation::~Simulation() {
  if (engine_) engine_->stop();
  if (camera_) camera_->stop();
  if (simulator_) simulator_->stop();
  engine_.reset();
  simulator_.reset();  // 플러그인을 뗀다
  if (app_) app_->shutdown();
}

void Simulation::start() {
  simulator_->start();
  engine_->start();
}

void Simulation::start_quiet() { engine_->start(); }
void Simulation::step() { simulator_->runner().step_once(); }

void Simulation::watch_contacts() {  // 시뮬레이션 스레드
  const auto* model = world_->physics()->model();
  const auto* data = world_->physics()->data();
  const auto body = [&](int geom) { return geom < 0 ? 0 : model->geom_bodyid[geom]; };
  const auto name = [&](int id) { const char* text = mj_id2name(model, mjOBJ_BODY, id); return std::string(text != nullptr ? text : "?"); };
  const auto of_arm = [&](int id) { return id != 0 && model->body_rootid[id] == arm_root_; };
  if (arm_root_ < 0)
    for (int id = 1; id < model->nbody; ++id) if (name(id).find("link5") != std::string::npos) arm_root_ = model->body_rootid[id];
  for (int c = 0; c < data->ncon; ++c) {
    if (data->contact[c].dist >= 0.0) continue;
    int geom_b = data->contact[c].geom[1];
    int a = body(data->contact[c].geom[0]), b = body(geom_b);
    if (of_arm(a) == of_arm(b)) continue;
    if (of_arm(b)) std::swap(a, b), geom_b = data->contact[c].geom[0];
    if (model->body_weldid[a] == 0) continue;  // 밑판은 작업대에 붙어 있다
    std::lock_guard<std::mutex> lock(mutex_);
    const char* part = b == 0 ? mj_id2name(model, mjOBJ_GEOM, geom_b) : nullptr;  // 고정된 물건은 물리 엔진에서 세상 몸의 한 부분이다
    touched_.insert(name(a) + ">" + (part != nullptr ? std::string(part) : name(b)));
  }
}

std::set<std::string> Simulation::take_touched() {
  std::lock_guard<std::mutex> lock(mutex_);
  return std::exchange(touched_, {});
}

}  // namespace manipulator::sim
