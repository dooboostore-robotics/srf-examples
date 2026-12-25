#include "simulation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <stdexcept>
#include <utility>

#include "srf/bag/recorder.hpp"
#include "srf_engine/net/keys.hpp"
#include "srf_engine/time/time.hpp"

namespace physical_ai::sim {

using srf_engine::msgs::Pose2D;

// 책상 오른쪽 앞 (팔로워 쪽) 에 선 받침 위의 카메라. 책상 앞에 온 팔로워의 팔과 물체를 본다
class Simulation::Stand final : public srf_simulator::mounts::CameraMount {
 public:
  static std::string urdf() {
    const double at[3] = {0.42, -0.62, 0.62}, look[3] = {-0.02, 0.0, 0.18};
    // 광학 축: z = 보는 쪽, x = 오른쪽, y = 아래
    double z[3], n = 0.0;
    for (int i = 0; i < 3; ++i) z[i] = look[i] - at[i], n += z[i] * z[i];
    for (double& v : z) v /= std::sqrt(n);
    const double h = std::hypot(z[0], z[1]), x[3] = {z[1] / h, -z[0] / h, 0.0};
    const double y[3] = {z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]};
    char text[600];
    std::snprintf(text, sizeof(text),
                  R"(<robot name="stand"><link name="base_footprint"/><link name="camera_color_optical_frame"/><joint name="camera" type="fixed"><parent link="base_footprint"/><child link="camera_color_optical_frame"/><origin xyz="%.4f %.4f %.4f" rpy="%.5f %.5f %.5f"/></joint></robot>)",
                  at[0], at[1], at[2], std::atan2(y[2], z[2]), -std::asin(x[2]), std::atan2(x[1], x[0]));
    return text;
  }
  void set_camera_callback(const void* camera, std::function<void(double)> callback) override { clock_.set(camera, std::move(callback)); }
  [[nodiscard]] Pose2D base_pose() const override { return {}; }
  [[nodiscard]] std::map<std::string, double> joint_positions() const override { return {}; }
  void step(double time, double dt) { clock_.step(time, dt); }

 private:
  srf_simulator::mounts::CameraClock clock_;
};

namespace {
srf_simulator::WorldConfig world_config(const SimulationOptions& options) {
  std::string file = options.world;
  if (file.empty()) {
    for (const auto& [on, name] : {std::pair{options.desk, "desk"}, {options.room, "room"}, {options.seams, "seams"}})
      if (on) file += (file.empty() ? "" : "-") + std::string(name);
    file = std::string(PHYSICAL_AI_CONFIGS_DIR) + "/worlds/" + (file.empty() ? "floor" : file) + ".yaml";
  }
  auto config = srf_simulator::WorldConfig::load(file, packages());
  for (const auto& [name, start] : {std::pair{std::string("leader"), options.leader_start}, {std::string("follower"), options.follower_start}}) {
    const auto robot = std::find_if(config.robots.begin(), config.robots.end(), [&](const auto& one) { return one.name == name; });
    const auto body = std::find_if(config.objects.begin(), config.objects.end(), [&](const auto& one) { return one.name == name; });
    if (robot == config.robots.end() || body == config.objects.end() || robot->object != name || !robot->arm) throw std::runtime_error(file + ": 팔 달린 로봇 " + name + " (몸의 이름도 " + name + ") 가 없다");
    if (name == "leader" && !options.with_leader) config.robots.erase(robot), config.objects.erase(body);
    else if (start) body->pose.x = start->x, body->pose.y = start->y, body->pose.yaw = start->theta;
  }
  if (config.robots.size() != (options.with_leader ? 2U : 1U)) throw std::runtime_error(file + ": 로봇은 leader 와 follower 둘이다");
  return config;
}
}  // namespace

Simulation::Simulation(SimulationOptions options)
    : options_(std::move(options)), time_(std::make_shared<srf_engine::SimulatedTimeSource>()), 
      world_(world_config(options_), [this](const srf_simulator::ObjectConfig& body, const srf_simulator::RobotConfig& robot) {  // 몸은 진실만, 잡음은 장치가 넣는다
        return std::make_unique<HandGuidedTurtleBot>(body, robot, false, options_.seed + (robot.name == "leader" ? 0 : 1));
      }),
       simulator_(std::make_unique<srf_simulator::Simulator>(world_)) {
  if (options_.desk_camera) {
    realsense_srf::sim::SimulatedRealSenseOptions camera;
    camera.serial = "sim";
    camera.urdf_text = Stand::urdf();
    camera.color_link = camera.depth_link = "camera_color_optical_frame";
    camera.noisy = options_.noisy;
    camera.seed = options_.seed;
    stand_ = std::make_unique<Stand>();
    desk_camera_ = std::make_unique<realsense_srf::sim::SimulatedRealSense>(camera);
    desk_camera_->attach(*stand_, &world_, &world_);
    simulator_->runner().add_listener([this](srf_simulator::World& world) { stand_->step(world.time(), simulator_->runner().dt()); });
  }
  if (options_.with_leader) {
    add_robot(leader_, "leader", options_.leader, options_.port, options_.seed);
    if (options_.network) {
      srf_engine::net::PeerNetworkOptions door;  // 리더의 보안이 켜져 있으면 그 공개키로 붙는다 (leader_link 가 목록에, 팔로워의 app.yaml 에 비밀키가 있어야 한다)
      options_.leader.app.add_network(door);
      const std::string host = options_.leader.bind == "0.0.0.0" ? "127.0.0.1" : options_.leader.bind;
      link_ = make_leader_link(srf_engine::net::PeerServer(host + ":" + std::to_string(options_.port), door.security_on() && !door.secret_key.empty() ? srf_engine::net::public_key_of(door.secret_key) : ""), time_, options_.follower.app);
    }
  }
  add_robot(follower_, options_.follower_name, options_.follower, options_.port + 1, options_.seed + 1);
}

Simulation::~Simulation() {
  simulator_->stop();
  if (link_) link_->shutdown();  // 리더의 콜백이 노드보다 먼저 멈춘다
  if (desk_camera_) desk_camera_->stop();
  for (Robot* robot : {&follower_, &leader_}) if (robot->camera) robot->camera->stop();
  for (Robot* robot : {&follower_, &leader_}) {
    if (robot->engine) robot->engine->stop();
  }
  simulator_.reset();  // 플러그인을 뗀다
  for (Robot* robot : {&follower_, &leader_}) {
    robot->engine.reset();
    if (robot->app) robot->app->shutdown();  // 녹화 파일을 닫는다
  }
}

void Simulation::add_robot(Robot& robot, const std::string& name, const RobotConfig& config, int port, std::uint32_t seed) {
  const bool follower = &robot == &follower_;
  srf_engine::Context::Options app;
  app.name = app.network.name = name;
  app.time_source = time_;
  if (options_.network) {
    app.network.host = config.bind;
    app.network.port = static_cast<std::uint16_t>(port);
    app.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";  // 밖에서 온 cmd_vel 은 twist_mux 를 거친다 (multi-control-ws 와 같다)
    if (!options_.remote_commands)  // 듣는 노드가 없는 이름으로 돌린다
      for (const char* topic : {"cmd_vel", "cmd_vel_teleop", "arm_joint_command"}) app.network.receive_remap[topic] = std::string("ignored/") + topic;
    config.app.add_network(app.network);
  }
  srf_engine::Extensions extensions;
  if (follower && !options_.record.empty()) {
    srf::bag::RecorderOptions bag;
    bag.path = options_.record;
    bag.topics = recorded_topics();
    extensions.push_back(std::make_unique<srf::bag::Recorder>(bag));
  }
  robot.app = std::make_unique<srf_engine::App>(nullptr, app, std::move(extensions));

  robot.body = &dynamic_cast<HandGuidedTurtleBot&>(*world_.find(follower ? "follower" : "leader"));
  const Pose2D start = robot.body->pose;
  robot.body->set_manual_arm(false);
  if (follower && options_.follower_physics) robot.body->set_physics(*options_.follower_physics, options_.noisy, options_.unmodeled);
  const std::string urdf = read_urdf();
  auto mesh = std::make_shared<srf_simulator::render::RobotMesh>(urdf, std::filesystem::path(PHYSICAL_AI_URDF).parent_path().string());
  mesh->hide_link("end_effector_link");  // URDF 표시용 빨간 상자 (실물에는 없다). 카메라는 월드가 그린 로봇도 본다
  world_.add_robot_mesh(*robot.body, std::move(mesh));
  auto& slot = simulator_->add_robot(*robot.body, *robot.app);
  robot.opencr = std::make_unique<opencr_srf::sim::SimulatedOpenCr>(opencr_srf::sim::SimulatedOpenCrOptions{options_.noisy, seed, {}});
  simulator_->add_plugin(*robot.opencr, slot);
  if (options_.lidar) {
    lds03_srf::sim::SimulatedLdsOptions lds;
    lds.noisy = options_.noisy, lds.seed = seed;
    lds.blocked_sectors = {{135.0, 204.0}};  // 이 로봇은 뒤 왼쪽이 몸에 가려 늘 비었다 (recycling-ws 의 실기에서 잰 값)
    robot.lidar = std::make_unique<lds03_srf::sim::SimulatedLds>(lds);
    simulator_->add_plugin(*robot.lidar, slot);
  }
  if (options_.wrist_camera) {
    realsense_srf::sim::SimulatedRealSenseOptions wrist;
    wrist.urdf_path = PHYSICAL_AI_URDF;
    wrist.hidden_links = {"end_effector_link"};  // URDF 표시용 상자 (실물에는 없다)
    wrist.noisy = options_.noisy, wrist.seed = seed;
    robot.camera = std::make_unique<realsense_srf::sim::SimulatedRealSense>(wrist);
    simulator_->add_plugin(*robot.camera, slot);
  }

  EngineOptions engine;
  engine.gripper_mask = std::string(PHYSICAL_AI_GRIPPER_MASKS) + "/sim_realsense_gripper_ignore_mask.json";
  engine.robot_description = urdf;
  const auto& drive = *robot.body->robot().drive;
  engine.wheel_radius = follower ? drive.wheel_radius : options_.leader_wheel_radius;
  engine.wheel_separation = drive.wheel_separation;
  engine.leader_follower = config.leader_follower;
  engine.start = start;
  srf_engine::Context* leader = !follower || !options_.with_leader ? nullptr : link_ ? link_.get() : &leader_.app->context();
  if (follower && options_.leader_wheel_radius != drive.wheel_radius) engine.leader_follower["wheel_radius"] = options_.leader_wheel_radius;  // 리더의 바퀴 속도를 이 반지름으로 푼다
  robot.engine = std::make_unique<Engine>(robot.app->context(), *robot.opencr, robot.lidar.get(), robot.camera.get(), follower ? desk_camera_.get() : nullptr, leader, engine);
  robot.app->context().parameters().set("opencr", "control_read_period", srf_engine::ParamValue{options_.status_period});
  if (!robot.engine->start()) throw std::runtime_error(name + ": 엔진을 시작하지 못했다");
}

srf_engine::msgs::SetBoolResponse Simulation::set(Robot& robot, const std::string& service, bool on) {
  return robot.app->context().services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(service, {on});
}

}  // namespace physical_ai::sim
