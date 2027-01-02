// The whole app on the body in the simulator, without a window and faster than real time. What it did is looked up in the physics, not in what it says of itself
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <set>
#include <thread>

#include "engine/app.hpp"
#include "engine/engine.hpp"
#include "engine/nodes/poses/poses_node.hpp"
#include "lds03_srf/simulator/hardware/simulated_lds_hardware.hpp"
#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"
#include "simulator/chameleon_body.hpp"
#include "simulator/hardware/simulated_leg_board.hpp"
#include "simulator/world/chameleon_world.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_map/map_srv.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/simulator.hpp"
#include "engine/walk/floor.hpp"
#include "engine/walk/gait.hpp"
#include "test_framework.hpp"

namespace {
using srf_engine::hardware::EStop;

struct Chameleon {
  explicit Chameleon(bool stands, bool sees = false, const std::string& changes = "{}", const std::string& room = "room")  // changes: what is other than in configs/simulator/worlds/<room>.yaml
      : config(srf_engine::AppConfig::load(CHAMELEON_ROOT "/configs/app.yaml")),
        world(srf_simulator::WorldConfig::load(CHAMELEON_ROOT "/configs/simulator/worlds/test.yaml", srf_simulator::with_simulator_package(config.paths()), {{CHAMELEON_ROOT "/configs/simulator/worlds/test.yaml", "extends: ./" + room + ".yaml\nobjects: " + changes + "\n"}}), [](const srf_simulator::RobotConfig& one) { return std::make_unique<chameleon::ChameleonBody>(one, true, 42U); }),
        body(dynamic_cast<srf_simulator::robots::ArmRobot&>(*world.find("chameleon"))) {
    body.set_manual_arm(false);
    srf_engine::Context::Options o;
    o.name = "chameleon", o.packages = config.packages(), o.remappings = chameleon::Engine::remappings();
    o.artifacts_directory = (std::filesystem::temp_directory_path() / ("chameleon_test_" + std::to_string(getpid()))).string();
    std::filesystem::remove_all(o.artifacts_directory);  // no map of the test before
    o.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
    app = std::make_unique<srf_engine::App>(nullptr, o);
    chameleon::EngineOptions options;
    options.robot_description = chameleon::read_urdf(config), options.stand_at_start = stands, options.maps_directory = o.artifacts_directory + "/maps", options.policy_folder = chameleon::policy_folder(config, CHAMELEON_ROOT "/configs/app.yaml");
    simulator = std::make_unique<srf_simulator::Simulator>(world);
    auto& slot = simulator->add_robot(body, *app);
    simulator->add_plugin(left, slot), simulator->add_plugin(right, slot), simulator->add_plugin(lidar, slot);
    if (sees) {
      realsense_srf::simulator::SimulatedRealSenseOptions see;
      see.urdf_text = options.robot_description, see.urdf_dir = *srf_engine::resolve_package_uri(config.packages(), "package://chameleon_description/urdf");
      camera = std::make_unique<realsense_srf::simulator::SimulatedRealSenseHardware>(see);
      simulator->add_plugin(*camera, slot);
    }
    engine = std::make_unique<chameleon::Engine>(app->context(), left, right, lidar, camera.get(), options);
    node = std::make_unique<srf_engine::Node>(app->context(), "test");
    odometry = node->subscribe<srf_engine::msgs::Odometry>("odometry/filtered", [this](const srf_engine::msgs::Odometry& now) { believed = now; }, srf_engine::QOS_DEFAULT);
    pose = node->subscribe<srf_engine::msgs::PoseStamped>("body_pose_state", [this](const srf_engine::msgs::PoseStamped& now) { held = now; }, srf_engine::QOS_DEFAULT);
    scan = node->subscribe<srf_engine::msgs::LaserScan>("scan", [this](const srf_engine::msgs::LaserScan&) { ++scans; }, srf_engine::QOS_SENSOR_DATA);
    engine->start();
  }
  void walks_with(int feet) { app->context().parameters().set("walk_controller", "feet", srf_engine::ParamValue{static_cast<std::int64_t>(feet)}); }
  ~Chameleon() {
    std::printf("  12 V: the left board at most %.2f A (at %.1f s), the right one %.2f A (at %.1f s)\n", most_supply[0].first, most_supply[0].second, most_supply[1].first, most_supply[1].second);
    CHECK(std::max(most_supply[0].first, most_supply[1].first) < chameleon::kBoardAmperes);  // whatever it does
    engine->stop(), camera ? camera->stop() : void(), simulator->stop(), node.reset(), engine.reset(), app->shutdown(), std::filesystem::remove_all(app->context().artifacts_directory());
  }

  void run(double seconds, double x = 0.0, double y = 0.0, double yaw = 0.0) {
    for (int i = 0; i < static_cast<int>(std::lround(seconds * 100)); ++i) {
      if (i % 10 == 0 && (x != 0.0 || y != 0.0 || yaw != 0.0)) {
        srf_engine::msgs::Twist command;
        command.linear.x = x, command.linear.y = y, command.angular.z = yaw;
        node->publish("cmd_vel_teleop", command, srf_engine::QOS_COMMAND);
      }
      simulator->runner().step_once();
      std::this_thread::sleep_for(std::chrono::microseconds(200));  // the callbacks run on threads of their own
      if (const auto touched = body.arm_blocked_by(); !touched.empty() && touches.insert(touched).second) std::printf("  %.1f s: %s\n", node->now(), touched.c_str());
      touch_wall();
      const auto tilt = body.base_tilt();
      most_tilt = std::max(most_tilt, std::hypot(tilt[0], tilt[1]) * 57.2958);
      for (const auto* board : {&left, &right}) {
        double supply = 0.4;  // A, of the 12 V: the board and ten motors that do nothing. A motor of the XM430-W350 has 5.2 ohm and turns 1.8 V into 1 rad/s. One that is pushed back gives nothing back
        for (const auto& motor : board->motors()) {
          most_current = std::max(most_current, std::abs(motor.current)), squares += motor.current * motor.current, ++samples;
          if (std::isfinite(motor.current)) supply += std::max(0.0, motor.current * (5.2 * motor.current + 1.8 * motor.velocity) / 12.0);
        }
        if (auto& most = most_supply[board == &right]; supply > most.first) most = {supply, node->now()};
      }
    }
  }
  // How long and how hard it pushed against what stands around: everything of the world but the floor and the can
  void touch_wall() {
    const auto* physics = world.physics();
    const auto* model = physics->model();
    const auto* data = physics->data();
    const auto of = [&](int geom) -> std::string {
      const char* body_name = mj_id2name(model, mjOBJ_BODY, model->geom_bodyid[geom]);
      const char* name = mj_id2name(model, mjOBJ_GEOM, geom);
      return std::string(body_name ? body_name : "") + "/" + (name ? name : "");
    };
    double force = 0.0;
    std::string what;
    for (int c = 0; c < data->ncon; ++c) {
      const auto& contact = data->contact[c];
      if (contact.geom[0] < 0 || contact.geom[1] < 0) continue;
      const auto a = of(contact.geom[0]), b = of(contact.geom[1]);
      const bool first = a.starts_with("world/");
      if (first == b.starts_with("world/") || (first ? a : b) == "world/floor" || (first ? b : a).starts_with("solid_")) continue;  // solid_: the can
      mjtNum wrench[6];
      mj_contactForce(model, data, c, wrench);
      force += wrench[0], what = a + " - " + b;
    }
    if (force > 0.5) wall_time += 0.01, wall_force = std::max(wall_force, force);
    if (force > 0.5 && node->now() - last_wall > 1.0) std::printf("  wall: %.1f s at (%.2f, %.2f, %.0f deg): %s %.1f N\n", node->now(), body.pose.x, body.pose.y, body.pose.theta * 57.3, what.c_str(), force), [&] { for (int k = 0; k < model->nbody; ++k) { const char* n = mj_id2name(model, mjOBJ_BODY, k); if (n && std::string(n).ends_with("base_link")) std::printf("  really: z %.3f nose down %.3f rad\n", data->xpos[3 * k + 2], std::asin(-data->xmat[9 * k + 6])); } }(), std::fflush(stdout);
    if (force > 0.5) last_wall = node->now();
  }
  double wall_time = 0.0, wall_force = 0.0, last_wall = -1e9;
  void hold(double height, double roll, double pitch, double yaw) {
    srf_engine::msgs::PoseStamped pose;
    pose.header.frame_id = "base_footprint", pose.pose.position.z = height, pose.pose.orientation = srf_engine::math::from_rpy(roll, pitch, yaw);
    node->publish("body_pose", pose, srf_engine::QOS_COMMAND);
  }
  std::string ask(const char* service) {
    const auto answer = app->context().services().call<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>(service, {});
    return answer.success ? "" : answer.message;
  }
  bool can_in_basket() {  // in the physics
    const auto* can = world.find("can");
    const double c = std::cos(body.pose.theta), s = std::sin(body.pose.theta), dx = can->pose.x - body.pose.x, dy = can->pose.y - body.pose.y;
    const double x = c * dx + s * dy, y = -s * dx + c * dy;
    std::printf("  the can: %.1f %.1f cm from the middle of the body, %.1f cm over the plate\n", x * 100, y * 100, (can->z - height()) * 100);
    return std::abs(x + 0.065) < 0.035 && std::abs(y) < 0.035 && std::abs(can->z - height()) < 0.04;  // it has some room, and leans
  }
  [[nodiscard]] double height() const { return body.base_height() + 0.1235; }  // of the plate above the floor

  struct Beep { double at; int board, hertz, milliseconds; };
  std::vector<Beep> beeps;  // before the boards
  srf_engine::AppConfig config;
  srf_simulator::World world;
  srf_simulator::robots::ArmRobot& body;
  chameleon::SimulatedLegBoard left{"left", {"FL", "RL"}, [this](int hertz, int milliseconds) { beeps.push_back({node->now(), 0, hertz, milliseconds}); }},
      right{"right", {"FR", "RR"}, [this](int hertz, int milliseconds) { beeps.push_back({node->now(), 1, hertz, milliseconds}); }, &left};
  lds03_srf::simulator::SimulatedLdsHardware lidar{[] { lds03_srf::simulator::SimulatedLdsOptions o; o.noisy = false; return o; }()};
  std::unique_ptr<realsense_srf::simulator::SimulatedRealSenseHardware> camera;
  std::unique_ptr<srf_engine::App> app;
  std::unique_ptr<srf_simulator::Simulator> simulator;
  std::unique_ptr<chameleon::Engine> engine;
  std::unique_ptr<srf_engine::Node> node;
  srf_engine::Subscription<srf_engine::msgs::Odometry> odometry;
  srf_engine::Subscription<srf_engine::msgs::PoseStamped> pose;
  srf_engine::Subscription<srf_engine::msgs::LaserScan> scan;
  srf_engine::msgs::Odometry believed;
  srf_engine::msgs::PoseStamped held;  // what it says about its body
  int scans = 0;
  double most_tilt = 0.0, most_current = 0.0, squares = 0.0;
  long samples = 0;
  std::array<std::pair<double, double>, 2> most_supply{};  // A and s, of the left and the right board
  std::set<std::string> touches;  // the legs and the body that hit each other
};
}  // namespace

SRF_TEST(it_stands_and_walks_forward_sideways_and_around) {
  Chameleon chameleon(true);
  chameleon.walks_with(1);
  chameleon.run(5.0);
  std::printf("  standing: plate %.1f cm above the floor, tilt %.1f deg\n", chameleon.height() * 100, chameleon.most_tilt);
  CHECK(std::abs(chameleon.height() - 0.1235) < 0.01 && chameleon.most_tilt < 2.0);
  for (const auto& way : {std::array{1.0, 0.0, 0.0}, std::array{-1.0, 0.0, 0.0}, std::array{0.0, -1.0, 0.0}, std::array{0.0, 1.0, 0.0}, std::array{0.0, 0.0, 1.0}}) {
    const auto from = chameleon.body.pose;
    const auto believed = chameleon.believed.pose.pose;
    chameleon.most_tilt = chameleon.most_current = chameleon.squares = 0.0, chameleon.samples = 0;
    chameleon.run(20.0, way[0], way[1], way[2]);
    chameleon.run(5.0);
    const auto to = chameleon.body.pose;
    const double dx = to.x - from.x, dy = to.y - from.y, turned = std::remainder(to.theta - from.theta, 2.0 * 3.14159265358979);
    const double ahead = std::cos(from.theta) * dx + std::sin(from.theta) * dy, left = -std::sin(from.theta) * dx + std::cos(from.theta) * dy;
    const auto now = chameleon.believed.pose.pose;
    std::printf("  (%.0f %.0f %.0f) for 20 s: %.1f cm ahead, %.1f cm left, %.0f deg. It believes %.1f cm. Tilt at most %.1f deg, current at most %.2f A, rms %.2f A\n", way[0], way[1], way[2], ahead * 100, left * 100, turned * 57.2958,
                100 * std::hypot(now.position.x - believed.position.x, now.position.y - believed.position.y), chameleon.most_tilt, chameleon.most_current, std::sqrt(chameleon.squares / static_cast<double>(chameleon.samples)));
    CHECK(chameleon.most_tilt < 3.0 && std::abs(chameleon.height() - 0.1235) < 0.015);
    if (way[0] != 0.0) CHECK(ahead * way[0] > 0.75 && std::abs(left) < 0.05);
    if (way[1] != 0.0) CHECK(left * way[1] > 0.75 && std::abs(ahead) < 0.05);
    if (way[2] != 0.0) CHECK(std::abs(turned) > 2.5 && std::hypot(ahead, left) < 0.08);
  }
  for (int i = 0; i < 12; ++i) chameleon.run(1.0 + 0.3 * i, i % 3 == 0 ? 1.0 : -0.7, i % 4 == 1 ? 1.0 : -0.5, i % 2 == 0 ? 1.0 : -1.0);  // a stick that is thrown about
  chameleon.run(5.0);
  CHECK(chameleon.most_tilt < 5.0 && std::abs(chameleon.height() - 0.1235) < 0.015);
  for (const auto& touched : chameleon.touches) std::printf("  touched: %s\n", touched.c_str());
  CHECK(chameleon.touches.empty());
}

SRF_TEST(it_walks_twice_as_fast_with_two_feet_at_a_time) {
  Chameleon chameleon(true);
  chameleon.walks_with(1);
  chameleon.run(5.0);
  chameleon.run(3.0, 1.0);
  chameleon.walks_with(2);  // in the middle of a step
  chameleon.run(3.0, 1.0);
  for (const auto& way : {std::array{1.0, 0.0, 0.0}, std::array{-1.0, 0.0, 0.0}, std::array{0.0, -1.0, 0.0}, std::array{0.0, 1.0, 0.0}, std::array{0.0, 0.0, 1.0}}) {
    const auto from = chameleon.body.pose;
    const auto believed = chameleon.believed.pose.pose.position;
    chameleon.most_tilt = chameleon.most_current = 0.0;
    double turned = 0.0;
    for (int i = 0; i < 10; ++i) {
      const double before = chameleon.body.pose.theta;
      chameleon.run(1.0, way[0], way[1], way[2]), turned += std::remainder(chameleon.body.pose.theta - before, 2.0 * 3.14159265358979);
    }
    const auto to = chameleon.body.pose;
    const auto now = chameleon.believed.pose.pose.position;
    const double went = std::hypot(to.x - from.x, to.y - from.y), knows = std::hypot(now.x - believed.x, now.y - believed.y);
    std::printf("  (%.0f %.0f %.0f) for 10 s: %.1f cm, %.0f deg. It believes %.1f cm. Tilt at most %.1f deg, current at most %.2f A\n", way[0], way[1], way[2], went * 100, turned * 57.3, knows * 100, chameleon.most_tilt, chameleon.most_current);
    CHECK(chameleon.most_tilt < 8.0);
    if (way[2] == 0.0) CHECK(went > 0.75 && std::abs(knows - went) < 0.18 * went);
    else CHECK(turned > 1.5 && went < 0.12);
  }
  chameleon.run(5.0);
  CHECK(std::abs(chameleon.height() - 0.1235) < 0.01);
  for (const auto& touched : chameleon.touches) std::printf("  touched: %s\n", touched.c_str());
  CHECK(chameleon.touches.empty());
}

// The walk of a lizard with the longest steps, until the wall comes near and it draws its feet in: no way may shake it or ask too much of a board
SRF_TEST(it_walks_like_a_lizard_with_the_longest_steps) {
  Chameleon chameleon(true);
  chameleon.app->context().parameters().set("walk_controller", "pairs.step_length", srf_engine::ParamValue{0.26});
  chameleon.run(5.0);
  for (const auto& way : {std::array{1.0, 0.0, 0.0}, std::array{-1.0, 0.0, 0.0}, std::array{-1.0, 0.0, 1.0}, std::array{0.0, -1.0, 0.0}, std::array{0.0, 1.0, 0.0}, std::array{0.0, 0.0, 1.0}, std::array{1.0, 1.0, 0.0}}) {
    chameleon.most_tilt = 0.0, chameleon.most_supply = {};
    chameleon.run(3.0, way[0], way[1], way[2]);
    double went = 0.0;
    for (int i = 0; i < 20; ++i) {
      const auto before = chameleon.body.pose;
      chameleon.run(0.25, way[0], way[1], way[2]), went += std::hypot(chameleon.body.pose.x - before.x, chameleon.body.pose.y - before.y);
    }
    const double board = std::max(chameleon.most_supply[0].first, chameleon.most_supply[1].first);
    std::printf("  (%.0f %.0f %.0f): %.1f cm/s, tilt at most %.1f deg, one board at most %.2f A\n", way[0], way[1], way[2], went * 20.0, chameleon.most_tilt, board);
    CHECK(chameleon.most_tilt < 8.0), CHECK(board < chameleon::kBoardAmperes);
    chameleon.run(2.0);
  }
  CHECK(std::abs(chameleon.height() - 0.1235) < 0.01);
  CHECK(chameleon.touches.empty());
}

// A person only holds "forward", as fast as it goes: between two walls it draws the legs in and takes short steps, and behind them long ones again
SRF_TEST(it_gets_narrow_and_takes_short_steps_between_two_walls) {
  Chameleon chameleon(true, true, "{floor: {size: [12.2, 4.2, 0.003]}, north: {size: [12.2, 0.1, 1.0]}, south: {size: [12.2, 0.1, 1.0]}, east: {pose: {x: 6.05}}, west: {pose: {x: -6.05}}, can: {pose: {x: -2.0, y: 1.5}}, box: {pose: {x: 1.4, y: 1.7}}, left: {extends: package://srf_simulator/objects/wall.yaml, size: [1.0, 0.05, 0.5], pose: {x: 0.5, y: 0.365}}, right: {extends: package://srf_simulator/objects/wall.yaml, size: [1.0, 0.05, 0.5], pose: {x: 0.5, y: -0.325}}}\nrobots: {chameleon: {pose: {x: -2.8, y: 0.02}}}");  // 64 cm apart, x 0 to 1, in a longer room
  chameleon.app->context().parameters().set("walk_controller", "pairs.step_length", srf_engine::ParamValue{0.26});
  chameleon.run(6.0);
  double said = 0.0;  // m
  const auto walk = chameleon.node->subscribe<srf_engine::msgs::DiagnosticArray>("diagnostics", [&](const srf_engine::msgs::DiagnosticArray& now) {
    for (const auto& status : now.status) for (const auto& [key, value] : status.values) if (status.name == "Walk" && key == "step_length") said = std::stod(value);
  });
  const auto* physics = chameleon.world.physics();
  struct Part { double wide = 0.0, step = 0.0, from = 0.0, to = 0.0, seconds = 0.0; } before, between, behind;  // m
  for (int i = 0; i < 1000 && chameleon.body.pose.x < 3.6; ++i) {
    chameleon.run(0.05, 0.37);
    const auto at = chameleon.body.pose;
    Part* part = at.x > -1.7 && at.x < -1.2 ? &before : at.x > 0.1 && at.x < 0.9 ? &between : at.x > 2.7 ? &behind : nullptr;
    if (part == nullptr) continue;
    if (part->seconds == 0.0) part->from = at.x;
    part->to = at.x, part->seconds += 0.05;
    part->step = std::max(part->step, said);
    for (int id = 0; id < physics->model()->nbody; ++id) {
      const std::string name = mj_id2name(physics->model(), mjOBJ_BODY, id) ? mj_id2name(physics->model(), mjOBJ_BODY, id) : "";
      if (name.find("gripper_left_link") == std::string::npos) continue;
      const double x = physics->data()->xpos[3 * id] - at.x, y = physics->data()->xpos[3 * id + 1] - at.y;
      const double aside = std::cos(at.theta) * y - std::sin(at.theta) * x;
      part->wide = std::max(part->wide, 2.0 * std::abs(aside));
    }
  }
  for (const auto& [name, part] : {std::pair{"before", before}, {"between the walls", between}, {"behind them", behind}})
    std::printf("  %s: %.0f cm wide, a step is %.1f cm, %.0f cm/s\n", name, 100 * part.wide, 100 * part.step, 100 * (part.to - part.from) / std::max(0.05, part.seconds));
  std::printf("  at the end (%.2f, %.2f), tilt at most %.1f deg, wall %.2f s\n", chameleon.body.pose.x, chameleon.body.pose.y, chameleon.most_tilt, chameleon.wall_time);
  CHECK(chameleon.body.pose.x > 3.5 && chameleon.wall_time == 0.0);
  CHECK(between.wide < before.wide - 0.08 && between.step < 0.12);
  CHECK(between.step > 0.0 && behind.step > 0.15);  // as the tab Legs shows it
}

// Each OpenCR has an IMU: one topic for the localization, and it goes on with one of them
// imu/data is one out of both boards, each where its TF says. While it walks its tilt is that of the body, and it goes on when a board is gone
SRF_TEST(the_imus_of_both_boards_become_one) {
  Chameleon chameleon(true);
  srf_engine::msgs::Imu merged;
  int came = 0;
  double off = 0.0, late = 0.0;
  std::map<long, std::array<double, 2>> real;  // by the time in 10 ms
  const auto imu = chameleon.node->subscribe<srf_engine::msgs::Imu>("imu/data", [&](const srf_engine::msgs::Imu& now) {
    const auto told = srf_engine::math::to_rpy(now.orientation);
    merged = now, ++came, late = std::max(late, chameleon.node->now() - now.header.stamp);
    if (const auto then = real.find(std::lround(now.header.stamp * 100)); then != real.end()) off = std::max(off, std::hypot(told.roll - then->second[0], told.pitch - then->second[1]));
  }, srf_engine::QOS_SENSOR_DATA);
  chameleon.run(5.0), came = 0, off = late = 0.0;
  for (int i = 0; i < 500; ++i) {
    chameleon.run(0.01, 0.2);
    const auto tilt = chameleon.body.base_tilt();
    real[std::lround(chameleon.node->now() * 100)] = {tilt[0], tilt[1]};
  }
  std::printf("  %d in 5 s, tilt off by at most %.2f deg, at most %.0f ms late\n", came, off * 57.3, 1e3 * late);
  CHECK(came > 240 && merged.header.frame_id == "base_link" && merged.orientation_covariance[0] >= 0.0);
  CHECK(off < 0.03 && late < 0.035);
  chameleon.run(3.0);
  chameleon.left.disconnect(), came = 0, chameleon.run(1.0);
  CHECK(came > 40);
}

SRF_TEST(it_sits_down_stands_up_and_an_e_stop_holds_or_drops_it) {
  Chameleon chameleon(false);
  chameleon.run(2.0, 1.0);
  CHECK(std::hypot(chameleon.body.pose.x - 0.02, chameleon.body.pose.y - 0.02) < 0.02);  // nobody said "stand": it does not walk
  CHECK(chameleon.ask("sit").empty());
  chameleon.run(5.0);
  std::printf("  sitting: plate %.1f cm above the floor\n", chameleon.height() * 100);
  CHECK(chameleon.height() < 0.08);
  CHECK(chameleon.ask("stand").empty());
  chameleon.run(5.0);
  CHECK(std::abs(chameleon.height() - 0.1235) < 0.012);

  chameleon.run(4.0, 1.0);
  const auto call = [&](const char* service, const std::string& text) { return chameleon.app->context().services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>(service, {text}); };
  CHECK(call("hardware/e_stop_trigger", "1").success);
  chameleon.run(0.5);
  const auto stopped = chameleon.body.pose;
  chameleon.run(3.0, 1.0);
  std::printf("  E-STOP that holds: moved %.1f mm, plate %.1f cm\n", 1000 * std::hypot(chameleon.body.pose.x - stopped.x, chameleon.body.pose.y - stopped.y), chameleon.height() * 100);
  CHECK(std::hypot(chameleon.body.pose.x - stopped.x, chameleon.body.pose.y - stopped.y) < 0.01 && chameleon.height() > 0.10);
  CHECK(!chameleon.ask("stand").empty());
  CHECK(call("hardware/e_stop_trigger", "0").success);
  chameleon.run(3.0);
  std::printf("  E-STOP that lets go: plate %.1f cm\n", chameleon.height() * 100);
  CHECK(chameleon.height() < 0.08);

  chameleon.right.disconnect();
  CHECK(!chameleon.ask("stand").empty());
}

SRF_TEST(the_window_draws_it_where_it_is) {
  const auto config = srf_engine::AppConfig::load(CHAMELEON_ROOT "/configs/app.yaml");
  chameleon::ChameleonWorld world(srf_simulator::WorldConfig::load(CHAMELEON_ROOT "/configs/simulator/worlds/room.yaml", srf_simulator::with_simulator_package(config.paths())),
                                  [](const srf_simulator::RobotConfig& robot) { return std::make_unique<chameleon::ChameleonBody>(robot, false, 42U); });
  auto& body = dynamic_cast<srf_simulator::robots::ArmRobot&>(*world.find("chameleon"));
  std::vector<srf_simulator::render::Instance> before, now;
  world.add_render_instances(before);
  world.draw(body, std::make_shared<srf_simulator::render::RobotMesh>(chameleon::read_urdf(config), *srf_engine::resolve_package_uri(config.packages(), "package://chameleon_description/urdf")));
  const double tilt = 0.4;  // nose down
  body.z = -0.05, body.orientation = {std::cos(tilt / 2.0), 0.0, std::sin(tilt / 2.0), 0.0};
  world.add_render_instances(now);
  const auto& plate = now.at(before.size()).pose;  // the first part of the body: the upper plate
  const auto up = plate.rotate({0.0, 0.0, 1.0});
  std::printf("  drawn: plate %.4f m above the floor, tilted by %.3f rad\n", plate.t.z, std::acos(up.z));
  CHECK(std::abs(plate.t.z - (body.z + 0.1235 * std::cos(tilt))) < 1e-3 && std::abs(std::acos(up.z) - tilt) < 1e-3);
}

SRF_TEST(it_stands_high_and_low_and_tilts_and_twists) {
  Chameleon chameleon(true);
  chameleon.run(3.0);
  const double yaw = chameleon.body.pose.theta;
  for (const auto& way : {std::array{0.21, 0.0, 0.0, 0.0}, std::array{0.14, 0.0, -0.65, 0.0}, std::array{0.14, 0.0, 0.6, 0.0}, std::array{0.1235, 0.5, 0.0, 0.0}, std::array{0.07, 0.0, 0.0, 0.0}, std::array{0.1235, 0.2, 0.0, 0.0}, std::array{0.1235, -0.2, 0.0, 0.0}, std::array{0.1235, 0.0, 0.2, 0.0}, std::array{0.1235, 0.0, -0.2, 0.0}, std::array{0.1235, 0.0, 0.0, 0.4}, std::array{0.15, 0.1, 0.1, -0.2}}) {
    chameleon.hold(way[0], way[1], way[2], way[3]);
    chameleon.run(4.0);
    const int before = chameleon.scans;
    chameleon.run(1.0);
    const auto tilt = chameleon.body.base_tilt();
    const double turned = std::remainder(chameleon.body.pose.theta - yaw, 6.28318530718);
    const auto says = srf_engine::math::to_rpy(chameleon.held.pose.orientation);
    std::printf("  asked %.1f cm %.0f %.0f %.0f deg: is %.1f cm %.0f %.0f %.0f deg, says %.1f cm %.0f %.0f %.0f deg, %d scans\n", way[0] * 100, way[1] * 57.3, way[2] * 57.3, way[3] * 57.3, chameleon.height() * 100, tilt[0] * 57.3, tilt[1] * 57.3, turned * 57.3,
                chameleon.held.pose.position.z * 100, says.roll * 57.3, says.pitch * 57.3, says.yaw * 57.3, chameleon.scans - before);
    CHECK(std::abs(tilt[0] - way[1]) < 0.04 && std::abs(tilt[1] - way[2]) < 0.04 && std::abs(turned - way[3]) < 0.06);
    CHECK(std::abs(chameleon.held.pose.position.z - way[0]) < 0.01 && std::abs(says.roll - tilt[0]) < 0.04 && std::abs(says.pitch - tilt[1]) < 0.04);
    if (way[1] == 0.0 && way[2] == 0.0) CHECK(std::abs(chameleon.height() - way[0]) < 0.012);
    CHECK((way[1] == 0.0 && way[2] == 0.0) == (chameleon.scans > before));  // tilted: no scans for the map
  }
  chameleon.hold(9.0, 2.0, -2.0, 3.0);  // more than it can: as far as the legs reach
  chameleon.run(5.0);
  CHECK(chameleon.height() > 0.10 && chameleon.most_tilt < 45.0);
  chameleon.hold(0.1235, 0.0, -0.7, 0.0);  // so far its back end would be on the floor
  chameleon.run(5.0);
  const double nose_up = -chameleon.body.base_tilt()[1], back_end = chameleon.body.base_height() + (0.1235 - 0.054) * std::cos(nose_up) - 0.133 * std::sin(nose_up);
  std::printf("  nose up as far as it goes: %.1f deg, the back end %.1f cm over the floor\n", nose_up * 57.3, 100 * back_end);
  CHECK(nose_up > 0.45 && back_end > 0.003);
  chameleon.hold(0.1235, 0.0, 0.0, 0.0), chameleon.run(3.0);
  for (const double up : {0.3, -0.3, 0.3}) {  // the keys I and K of the teleop, as for a drone
    const double before = chameleon.height();
    for (int i = 0; i < 20; ++i) {
      srf_engine::msgs::Twist command;
      command.linear.z = up;
      chameleon.node->publish("cmd_vel_teleop", command, srf_engine::QOS_COMMAND), chameleon.run(0.1);
    }
    chameleon.run(1.0);
    std::printf("  %s: %.1f cm\n", up > 0 ? "up" : "down", chameleon.height() * 100);
    CHECK((chameleon.height() - before) * up > 0.0 && std::abs(chameleon.height() - (up > 0 ? 0.20 : 0.07)) < 0.03);
  }
  const auto from = chameleon.body.pose;
  chameleon.run(8.0, 1.0);  // it gets level by itself, and walks
  chameleon.run(3.0);
  CHECK(std::hypot(chameleon.body.pose.x - from.x, chameleon.body.pose.y - from.y) > 0.08 && std::abs(chameleon.height() - 0.1235) < 0.012);
  CHECK(chameleon.touches.empty());
  for (const auto& touched : chameleon.touches) std::printf("  touched: %s\n", touched.c_str());
}

namespace {
void dances(const std::string& name) {
  Chameleon chameleon(true);
  chameleon.run(5.0);
  const auto& show = chameleon::dances().at(name);
  double seconds = 0.0;
  for (const auto& step : show.steps) seconds += step.seconds;
  std::size_t notes = 0;
  for (const auto& voice : show.voices) {
    double music = 0.0;
    for (const auto& note : voice) music += note.seconds, notes += note.hertz > 0 ? 1 : 0;
    CHECK(std::abs(music - seconds) < 1e-6);  // both voices and the steps end together
  }
  const auto from = chameleon.body.pose;
  chameleon.most_tilt = chameleon.most_current = 0.0;
  const double began = chameleon.node->now();
  CHECK((chameleon.app->context().services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>("pose", {name}).success));
  chameleon.run(seconds + 2.0);
  const auto tilt = chameleon.body.base_tilt();
  const double went = std::hypot(chameleon.body.pose.x - from.x, chameleon.body.pose.y - from.y), last = chameleon.beeps.empty() ? 0.0 : chameleon.beeps.back().at - began;
  std::printf("  %s: %.1f s, %zu notes, the last at %.1f s. Tilt at most %.1f deg, current at most %.2f A. It ends %.1f cm and %.0f deg from where it began\n", name.c_str(), seconds, chameleon.beeps.size(), last, chameleon.most_tilt,
              chameleon.most_current, went * 100, 57.3 * std::remainder(chameleon.body.pose.theta - from.theta, 6.28318530718));
  CHECK(chameleon.beeps.size() == notes && last < seconds);
  CHECK(chameleon.most_tilt < 16.0 && went < 0.2 && std::hypot(tilt[0], tilt[1]) < 0.03 && std::abs(chameleon.height() - 0.1235) < 0.01);
  for (const auto& touched : chameleon.touches) std::printf("  touched: %s\n", touched.c_str());
  CHECK(chameleon.touches.empty());
}
}  // namespace

namespace {
void shows_on_the_floor(const std::string& name) {
  Chameleon chameleon(true);
  std::string state;
  const auto states = chameleon.node->subscribe<srf_engine::msgs::String>("legs_state", [&state](const srf_engine::msgs::String& now) { state = now.data; }, srf_engine::QOS_LATCHED);
  chameleon.run(5.0);
  const auto from = chameleon.body.pose;
  const auto& show = chameleon::dances().at(name);
  double other = 0.0;
  for (const auto& note : show.voices[1]) other += note.seconds;
  CHECK(std::abs(show.seconds() - other) < 1e-6);
  CHECK((chameleon.app->context().services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>("pose", {name}).success));
  for (int i = 0; i < 100 && state != "lying"; ++i) chameleon.run(0.1);
  CHECK(state == "lying");
  const double height = chameleon.height();
  double off = 0.0;  // rad, how far the joints are behind the show
  const double began = chameleon.node->now();
  while (state == "lying") {
    chameleon.run(0.1);
    const double time = chameleon.node->now() - began;
    if (time < 2.0 || time > show.seconds() - 0.3) continue;
    const auto wanted = show.arms(time);
    const auto motors = chameleon.left.motors();
    for (std::size_t i = 0; i < 4; ++i) off = std::max(off, std::abs(motors[i].position - wanted[0][i]));
  }
  for (int i = 0; i < 150 && state != "standing"; ++i) chameleon.run(0.1);
  chameleon.run(1.0);
  const auto tilt = chameleon.body.base_tilt();
  const auto believed = chameleon.believed.pose.pose.position;
  std::printf("  %s: %.1f s, lying %.1f cm high, the arms at most %.2f rad behind, tilt at most %.1f deg, current at most %.2f A. Then %s, %.1f cm and %.0f deg from where it was (it believes %.1f cm)\n", name.c_str(), show.seconds(), height * 100, off,
              chameleon.most_tilt, chameleon.most_current, state.c_str(), 100 * std::hypot(chameleon.body.pose.x - from.x, chameleon.body.pose.y - from.y), 57.3 * std::remainder(chameleon.body.pose.theta - from.theta, 6.28318530718), 100 * std::hypot(believed.x, believed.y));
  CHECK(state == "standing" && std::hypot(tilt[0], tilt[1]) < 0.03 && std::abs(chameleon.height() - 0.1235) < 0.01);
  for (const auto& touched : chameleon.touches) std::printf("  touched: %s\n", touched.c_str());
  CHECK(chameleon.touches.empty());
}
}  // namespace

SRF_TEST(it_salutes) {
  Chameleon chameleon(true);
  std::string state;
  const auto states = chameleon.node->subscribe<srf_engine::msgs::String>("legs_state", [&state](const srf_engine::msgs::String& now) { state = now.data; }, srf_engine::QOS_LATCHED);
  chameleon.run(5.0);
  CHECK((chameleon.app->context().services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>("pose", {"salute"}).success));
  std::array<double, 4> salute{};
  for (int i = 0; i < 180; ++i) {
    chameleon.run(0.1);
    if (chameleon.beeps.size() == 10)  // in the middle of the music
      for (std::size_t k = 0; k < 4; ++k) salute[k] = chameleon.right.motors()[k].position;
  }
  std::printf("  salute: FR at %.2f %.2f %.2f %.2f rad, %zu notes, then %s. Tilt at most %.1f deg\n", salute[0], salute[1], salute[2], salute[3], chameleon.beeps.size(), state.c_str(), chameleon.most_tilt);
  std::size_t notes = 0;
  for (const auto& voice : chameleon::fanfare().voices)
    for (const auto& note : voice) notes += note.hertz > 0 ? 1 : 0;
  CHECK(std::abs(salute[1] - 0.45) < 0.1 && std::abs(salute[3] + 1.75) < 0.1 && chameleon.beeps.size() == notes && state == "standing");
  for (const auto& touched : chameleon.touches) std::printf("  touched: %s\n", touched.c_str());
  CHECK(chameleon.touches.empty());
}
SRF_TEST(it_ripples_on_the_floor) { shows_on_the_floor("ripple"); }
SRF_TEST(it_swims_on_the_floor) { shows_on_the_floor("swim"); }
SRF_TEST(it_flies_like_superman) { shows_on_the_floor("superman"); }
SRF_TEST(it_flaps_like_a_bird) { shows_on_the_floor("bird"); }
SRF_TEST(it_snaps_like_a_crab) { shows_on_the_floor("crab"); }
SRF_TEST(it_dances_to_retro) { dances("retro"); }
SRF_TEST(it_dances_to_ballad) { dances("ballad"); }
SRF_TEST(it_dances_to_band) { dances("band"); }
SRF_TEST(it_dances_to_latin) { dances("latin"); }
SRF_TEST(it_dances_to_edm) { dances("edm"); }
SRF_TEST(it_wiggles_with_its_feet_on_the_floor) { dances("wiggle"); }

SRF_TEST(it_takes_every_pose_and_shows_what_it_can) {
  Chameleon chameleon(true);
  chameleon.run(4.0);
  const auto ask = [&](const std::string& name) { return chameleon.app->context().services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>("pose", {name}).success; };
  std::string state;
  const auto states = chameleon.node->subscribe<srf_engine::msgs::String>("legs_state", [&state](const srf_engine::msgs::String& now) { state = now.data; }, srf_engine::QOS_LATCHED);
  CHECK(!ask("fly"));
  const auto from = chameleon.body.pose;
  for (const auto& [name, show] : chameleon::PosesNode::poses()) {
    if (!show.voices[0].empty()) continue;  // the dances: the next test
    const auto& steps = show.steps;
    double seconds = 3.0;
    for (const auto& step : steps) seconds += step.seconds;
    CHECK(ask(name));
    chameleon.run(seconds);
    const auto& last = steps.back();
    const auto now = srf_engine::math::to_rpy(chameleon.held.pose.orientation);
    const auto tilt = chameleon.body.base_tilt();
    std::printf("  %-11s %4.1f s: %.1f cm %.0f %.0f %.0f deg (really %.1f cm %.0f %.0f deg)\n", name.c_str(), seconds, chameleon.held.pose.position.z * 100, now.roll * 57.3, now.pitch * 57.3, now.yaw * 57.3, chameleon.height() * 100, tilt[0] * 57.3, tilt[1] * 57.3);
    CHECK(std::abs(chameleon.held.pose.position.z - last.height) < 0.01 && std::abs(now.roll - last.roll) < 0.04 && std::abs(now.pitch - last.pitch) < 0.04 && std::abs(now.yaw - last.yaw) < 0.05);
    CHECK(std::abs(tilt[0] - last.roll) < 0.05 && std::abs(tilt[1] - last.pitch) < 0.05);
  }
  CHECK(ask("level"));
  chameleon.run(2.0);
  CHECK(ask("retro"));
  chameleon.run(1.0);
  CHECK(ask("wave"));  // the next one takes over from it
  double highest = 0.0;
  for (int i = 0; i < 160; ++i) {
    chameleon.run(0.1);
    const auto motors = chameleon.left.motors();
    const double a = motors[1].position, b = a + motors[2].position, c = b + motors[3].position;  // from upright: upper arm; from level: forearm, hand
    highest = std::max(highest, chameleon.height() + 0.0765 + 0.128 * std::cos(a) - 0.024 * std::sin(a) - 0.124 * std::sin(b) - 0.126 * std::sin(c));
  }
  std::printf("  wave: the hand up to %.2f m, then %s. It moved %.1f cm in all\n", highest, state.c_str(), 100 * std::hypot(chameleon.body.pose.x - from.x, chameleon.body.pose.y - from.y));
  CHECK(highest > 0.48 && state == "standing");
  CHECK(ask("retro"));
  chameleon.run(3.0);
  srf_engine::msgs::Twist ahead;
  ahead.linear.x = 1.0;
  for (int i = 0; i < 40; ++i) chameleon.node->publish("cmd_vel_teleop", ahead, srf_engine::QOS_COMMAND), chameleon.run(0.1);
  chameleon.run(2.0);  // walking ends the show
  const auto tilt = chameleon.body.base_tilt();
  CHECK(std::hypot(chameleon.body.pose.x - from.x, chameleon.body.pose.y - from.y) > 0.05 && std::hypot(tilt[0], tilt[1]) < 0.03);
  for (const auto& touched : chameleon.touches) std::printf("  touched: %s\n", touched.c_str());
  CHECK(chameleon.touches.empty());
}

namespace {
void stands_on_three_legs(const std::string& leg) {
  const double side = leg == "FL" ? 1.0 : -1.0;
  Chameleon chameleon(true);
  chameleon.run(3.0);
  srf_engine::ActionClient<srf_manipulation::MoveGroupGoal, srf_manipulation::MoveGroupFeedback, srf_manipulation::MoveGroupResult> client(*chameleon.node, leg + "/" + srf_manipulation::MOVE_ACTION);
  std::string state;
  const auto states = chameleon.node->subscribe<srf_engine::msgs::String>("legs_state", [&state](const srf_engine::msgs::String& now) { state = now.data; }, srf_engine::QOS_LATCHED);
  const auto arm = [&](const std::string& which) { return chameleon.app->context().services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>("arm", {which}).success; };
  CHECK(!arm("RL") && arm(leg));
  chameleon.run(5.0);
  CHECK(state == "arm" && !arm(leg == "FL" ? "FR" : "FL"));
  const auto from = chameleon.body.pose;
  for (const auto& way : {std::array{-0.785, -0.7, -0.9, -1.7}, std::array{-1.8, -0.7, -0.9, -1.7}, std::array{-1.8, 1.1, -0.8, 0.77}, std::array{-1.8, -0.7, -0.9, -1.7}, std::array{2.29, -0.7, -0.9, -1.7}, std::array{-0.785, -0.7, -0.9, -1.7}}) {  // folded, ahead, stretched out over the floor, back, over the basket
    srf_manipulation::MoveGroupGoal goal;
    goal.joint_goal = {side * way[0], way[1], way[2], way[3]}, goal.cartesian = false, goal.speed = 2.0;
    const auto handle = client.send_goal(goal);
    for (int i = 0; i < 100 && handle->status() == srf_engine::GoalStatus::Accepted; ++i) chameleon.run(0.1);
    const auto tilt = chameleon.body.base_tilt();
    std::printf("  arm %.1f %.1f %.1f %.1f: %s, tilt %.1f %.1f deg, plate %.1f cm, moved %.1f mm\n", way[0], way[1], way[2], way[3], handle->status() == srf_engine::GoalStatus::Succeeded ? "there" : "not there", tilt[0] * 57.3, tilt[1] * 57.3, chameleon.height() * 100,
                1000 * std::hypot(chameleon.body.pose.x - from.x, chameleon.body.pose.y - from.y));
    CHECK(handle->status() == srf_engine::GoalStatus::Succeeded && std::hypot(tilt[0], tilt[1]) < 0.06);
  }
  CHECK(chameleon.ask("stand").empty());
  chameleon.run(8.0);
  CHECK(state == "standing");
  const auto start = chameleon.body.pose;
  chameleon.run(8.0, 1.0);
  chameleon.run(3.0);
  CHECK(std::hypot(chameleon.body.pose.x - start.x, chameleon.body.pose.y - start.y) > 0.2);  // it is a foot again
  std::printf("  most tilt %.1f deg, most current %.2f A\n", chameleon.most_tilt, chameleon.most_current);
  for (const auto& touched : chameleon.touches) std::printf("  touched: %s\n", touched.c_str());
  CHECK(chameleon.touches.empty());
}
}  // namespace

SRF_TEST(it_stands_on_three_legs_while_the_left_one_is_an_arm) { stands_on_three_legs("FL"); }
SRF_TEST(it_stands_on_three_legs_while_the_right_one_is_an_arm) { stands_on_three_legs("FR"); }

namespace {
void picks_up_and_stows(const std::string& thing, const std::string& leg = "FL") {  // what stands in front of it, in YAML. leg: on that side; empty: it turns to look, so any
  Chameleon chameleon(true, true, "{can: " + thing + "}");
  chameleon.run(6.0);
  std::string status;
  const auto said = chameleon.node->subscribe<srf_engine::msgs::String>("pick_status", [&](const srf_engine::msgs::String& now) { status = now.data; }, srf_engine::QOS_LATCHED);
  const auto* can = chameleon.world.find("can");
  const auto press = [&](const char* button, const std::string& end) {
    std::string last;
    CHECK(chameleon.ask(button).empty());
    for (double seconds = 0.0; seconds < 90.0 && status != end && status.rfind("failed", 0) != 0; seconds += 0.1) {
      chameleon.run(0.1);
      if (status != last) std::printf("  %s %4.1f s %s: body (%.2f, %.2f), can (%.2f, %.2f) %.2f m high\n", button, seconds, status.c_str(), chameleon.body.pose.x, chameleon.body.pose.y, can->pose.x, can->pose.y, can->z), std::fflush(stdout), last = status;
    }
    return status == end;
  };
  CHECK(!chameleon.ask("stow").empty());  // nothing in the hand yet
  CHECK(press("pick", "holding"));
  chameleon.run(5.0);
  CHECK(can->z > 0.08);  // it still holds it
  const std::array<double, 2> grips{chameleon.left.motors()[4].current, chameleon.right.motors()[4].current};
  if (!leg.empty()) CHECK(grips[leg != "FL"] > 0.5 && grips[leg == "FL"] < 0.3);  // the right hand
  CHECK(press("stow", "stowed") && chameleon.can_in_basket());
  const auto from = chameleon.body.pose;
  chameleon.run(10.0, 1.0), chameleon.run(8.0, 0.0, 0.0, 1.0), chameleon.run(2.0);  // it rides along
  CHECK(std::hypot(chameleon.body.pose.x - from.x, chameleon.body.pose.y - from.y) > 0.2 && chameleon.can_in_basket());
  std::printf("  most tilt %.1f deg, most current %.2f A\n", chameleon.most_tilt, chameleon.most_current);
  for (const auto& touched : chameleon.touches) std::printf("  touched: %s\n", touched.c_str());
  CHECK(chameleon.touches.empty() && chameleon.most_tilt < 16.0);  // it nods by up to 14
}
}  // namespace

SRF_TEST(it_picks_up_what_is_in_front_of_it_and_stows_it) { picks_up_and_stows("{pose: {x: 0.9, y: -0.3}}", "FR"); }
SRF_TEST(it_picks_up_what_is_near_and_to_the_left) { picks_up_and_stows("{pose: {x: 0.6, y: 0.15}}"); }
SRF_TEST(it_picks_up_what_is_to_the_right) { picks_up_and_stows("{pose: {x: 0.6, y: -0.15}}", "FR"); }
SRF_TEST(it_steps_back_to_see_what_is_too_near) { picks_up_and_stows("{pose: {x: 0.36, y: -0.10}}", "FR"); }  // right in front of the camera
SRF_TEST(it_steps_back_to_see_what_is_beside_its_foot) { picks_up_and_stows("{pose: {x: 0.30, y: -0.33}}", ""); }
SRF_TEST(it_picks_up_a_carton) { picks_up_and_stows("{extends: package://srf_simulator/objects/emong_carton_choco_soft.yaml, pose: {x: 0.8, y: 0.1, yaw: 0.4}}"); }
SRF_TEST(it_picks_up_a_can_in_a_corner) {  // where the mission ends: walls on two sides, and it does not arrive exactly
  Chameleon chameleon(true, true, "{}\nrobots: {chameleon: {pose: {x: 3.35, y: 2.45, yaw: 0.785}}}", "arena");
  chameleon.run(6.0);
  std::string status, last;
  const auto said = chameleon.node->subscribe<srf_engine::msgs::String>("pick_status", [&](const srf_engine::msgs::String& now) { status = now.data; }, srf_engine::QOS_LATCHED);
  const auto* can = chameleon.world.find("can");
  const auto press = [&](const char* button, const std::string& end) {
    CHECK(chameleon.ask(button).empty());
    for (double seconds = 0.0; seconds < 120.0 && status != end && status.rfind("failed", 0) != 0; seconds += 0.1) {
      chameleon.run(0.1);
      if (status == last) continue;
      last = status;
      const auto at = chameleon.body.pose;
      const double dx = can->pose.x - at.x, dy = can->pose.y - at.y, c = std::cos(at.theta), s = std::sin(at.theta);
      std::printf("  %s %4.1f s %s: the can %.3f ahead, %.3f to the left, %.2f m high\n", button, seconds, status.c_str(), c * dx + s * dy, c * dy - s * dx, can->z), std::fflush(stdout);
    }
    return status == end;
  };
  CHECK(press("pick", "holding") && press("stow", "stowed"));
  CHECK(std::hypot(can->pose.x - chameleon.body.pose.x, can->pose.y - chameleon.body.pose.y) < 0.12 && can->z > 0.09);
  for (const auto& touched : chameleon.touches) std::printf("  touched: %s\n", touched.c_str());
  CHECK(chameleon.touches.empty() && chameleon.most_tilt < 16.0);
}
SRF_TEST(another_command_ends_what_it_does_and_then_it_does_that) {
  Chameleon chameleon(true, true);
  std::string legs, picks;
  const auto says_legs = chameleon.node->subscribe<srf_engine::msgs::String>("legs_state", [&](const srf_engine::msgs::String& now) { legs = now.data; }, srf_engine::QOS_LATCHED);
  const auto says_picks = chameleon.node->subscribe<srf_engine::msgs::String>("pick_status", [&](const srf_engine::msgs::String& now) { picks = now.data; }, srf_engine::QOS_LATCHED);
  const auto pose = [&](const char* name) {
    const auto answer = chameleon.app->context().services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>("pose", {name});
    std::printf("  %.1f s, %s: %s %s\n", chameleon.node->now(), legs.c_str(), name, answer.message.c_str());
    return answer.success;
  };
  const auto until = [&](const std::string& state, double seconds = 12.0) {
    for (double t = 0.0; t < seconds && legs != state; t += 0.1) chameleon.run(0.1);
    return legs == state;
  };
  chameleon.run(5.0);
  CHECK(pose("retro")), chameleon.run(4.0);
  CHECK(pose("swim") && until("lying")), chameleon.run(4.0);  // a dance, then one on the floor
  CHECK(pose("crab")), chameleon.run(2.0), CHECK(legs == "lying");
  CHECK(pose("wave") && until("arm")), chameleon.run(2.0);  // from the floor to a hand
  CHECK(pose("edm") && until("changing")), chameleon.beeps.clear();
  for (int i = 0; i < 150 && chameleon.beeps.empty(); ++i) chameleon.run(0.1);
  CHECK(!chameleon.beeps.empty()), chameleon.run(2.0);  // it dances: there is music
  CHECK(chameleon.ask("pick").empty());  // from a dance
  for (int i = 0; i < 120 && picks != "near"; ++i) chameleon.run(0.1);
  CHECK(picks == "near"), chameleon.run(2.0);
  CHECK(pose("salute") && until("arm"));  // while it goes to the can
  CHECK(picks == "stopped"), chameleon.run(3.0);
  CHECK(pose("level") && until("standing")), chameleon.beeps.clear(), chameleon.run(5.0);
  CHECK(legs == "standing" && chameleon.beeps.empty() && std::abs(chameleon.height() - 0.1235) < 0.01);  // and nothing begins again
  std::printf("  most tilt %.1f deg\n", chameleon.most_tilt);
  CHECK(chameleon.touches.empty());
}
SRF_TEST(it_says_so_when_there_is_nothing_to_pick_up) {
  Chameleon chameleon(true, true);
  chameleon.world.find("can")->pose.x = -2.5;  // behind it
  chameleon.run(6.0);
  std::string status;
  const auto said = chameleon.node->subscribe<srf_engine::msgs::String>("pick_status", [&](const srf_engine::msgs::String& now) { status = now.data; }, srf_engine::QOS_LATCHED);
  CHECK(chameleon.ask("pick").empty());
  for (int i = 0; i < 60 && status.rfind("failed", 0) != 0; ++i) chameleon.run(1.0);
  std::printf("  %s, now at %.2f %.2f\n", status.c_str(), chameleon.body.pose.x, chameleon.body.pose.y);
  CHECK(status.rfind("failed", 0) == 0 && chameleon.body.pose.x < -0.2 && chameleon.body.pose.x > -0.6 && std::abs(chameleon.body.pose.y - 0.02) < 0.15);  // it stepped back and looked around
}

SRF_TEST(it_walks_around_the_box_to_a_goal_behind_it) {
  Chameleon chameleon(true);
  chameleon.run(8.0);  // stands, and the first map is there
  const auto start = chameleon.body.pose;
  const auto* box = chameleon.world.find("box");
  const auto box_was = box->pose;
  srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> client(*chameleon.node, srf_nav::NAVIGATE_TO_POSE_ACTION);
  srf_nav::NavigateToPoseGoal goal;
  const double x = 2.2, y = 0.9;  // in the room. The map begins where the chameleon stood
  goal.pose.header = {chameleon.node->now(), "map"};
  goal.pose.pose.position = {x - start.x, y - start.y, 0.0};
  goal.pose.pose.orientation = srf_engine::math::from_yaw(1.5708);
  chameleon.hold(0.15, 0.0, 0.2, 0.0);  // it looks at the floor: for the goal it gets level by itself
  chameleon.run(4.0);
  const auto handle = client.send_goal(goal);
  double seconds = 0.0, nearest = 1e9;
  while (handle->status() == srf_engine::GoalStatus::Accepted && seconds < 400.0) {
    chameleon.run(1.0), seconds += 1.0;
    nearest = std::min(nearest, std::hypot(chameleon.body.pose.x - box->pose.x, chameleon.body.pose.y - box->pose.y));
    if (static_cast<int>(seconds) % 20 == 0) std::printf("  %3.0f s: (%.2f, %.2f), %.0f deg\n", seconds, chameleon.body.pose.x, chameleon.body.pose.y, chameleon.body.pose.theta * 57.2958);
  }
  const auto at = chameleon.body.pose;
  std::printf("  goal (%.2f, %.2f) 90 deg: after %.0f s it is at (%.2f, %.2f) %.0f deg, %.1f cm off, %.2f m from the middle of the box at the nearest\n", x, y, seconds, at.x, at.y, at.theta * 57.2958, 100 * std::hypot(at.x - x, at.y - y), nearest);
  CHECK(handle->status() == srf_engine::GoalStatus::Succeeded);
  CHECK(std::hypot(at.x - x, at.y - y) < 0.15 && std::abs(std::remainder(at.theta - 1.5708, 6.28318530718)) < 0.3);
  CHECK(std::hypot(box->pose.x - box_was.x, box->pose.y - box_was.y) < 0.005);  // it did not push it
  CHECK(chameleon.touches.empty());
}

// The whole job, on the track: it makes the map on the way to the far end and back, saves it, and then fetches the can with that map. About 20 minutes of its time
// The basket stands behind the lidar and the legs around it: where it is blind, standing and while it walks
SRF_TEST(its_own_body_hides_little_from_the_lidar) {
  Chameleon chameleon(true, false, "{}", "arena");
  chameleon.run(6.0);
  for (const double speed : {0.0, 0.04}) {
    std::array<int, 24> blind{};  // of 15 degrees each, 0 is ahead
    int scans = 0;
    const auto scan = chameleon.node->subscribe<srf_engine::msgs::LaserScan>("scan", [&](const srf_engine::msgs::LaserScan& now) {
      ++scans;
      for (std::size_t i = 0; i < now.ranges.size(); ++i) blind[(i + 7) % 360 / 15] += std::isfinite(now.ranges[i]) ? 0 : 1;
    }, srf_engine::QOS_SENSOR_DATA);
    chameleon.run(8.0, speed);
    double all = 0.0;
    std::printf("  %s: blind, %% of each 15 deg from ahead to the left:", speed > 0.0 ? "walks" : "stands");
    for (const int one : blind) all += one / 360.0 / scans, std::printf(" %.0f", 100.0 * one / 15.0 / scans);
    std::printf(" | all around %.0f %%\n", 100.0 * all);
    CHECK(all < 0.35);
  }
}

// The legs and the basket are left out of the scan where TF says they are, whatever it does, and a thing close to it stays
SRF_TEST(it_leaves_its_own_body_out_of_the_scan_and_nothing_else) {
  Chameleon chameleon(true, false, "{can: {pose: {x: 0.9, y: 1.7}}}");  // nothing within 60 cm of it
  int scans = 0, all = 0, own = 0, leaks = 0, lost = 0;
  double nearest = 9.0;
  std::vector<float> raw;
  const auto as_measured = chameleon.node->subscribe<srf_engine::msgs::LaserScan>("scan_raw", [&](const srf_engine::msgs::LaserScan& now) { raw = now.ranges; }, srf_engine::QOS_SENSOR_DATA);
  const auto scan = chameleon.node->subscribe<srf_engine::msgs::LaserScan>("scan", [&](const srf_engine::msgs::LaserScan& now) {
    ++scans;
    for (std::size_t i = 0; i < now.ranges.size(); ++i) {
      const float range = now.ranges[i];
      if (std::isfinite(range) && range < 0.6F) ++leaks, nearest = std::min(nearest, static_cast<double>(range));
      if (std::isnan(range)) ++own, lost += raw.size() == now.ranges.size() && raw[i] > 0.6F ? 1 : 0;
    }
    all += static_cast<int>(now.ranges.size());
  }, srf_engine::QOS_SENSOR_DATA);
  const auto ask = [&](const std::string& name) { return chameleon.app->context().services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>("pose", {name}).success; };
  const auto tell = [&](const char* what) {
    std::printf("  %-9s %3d scans, %2.0f %% its own body, %d of %d beams of it left in (nearest %.2f m), %d of the room left out\n", what, scans, 100.0 * own / std::max(1, all), leaks, all, nearest, lost), std::fflush(stdout);
    CHECK(scans > 5 && own > 0 && leaks == 0 && lost == 0);
    scans = all = own = leaks = lost = 0, nearest = 9.0;
  };
  chameleon.run(6.0), tell("stands");
  for (const int feet : {1, 2}) {
    chameleon.walks_with(feet);
    chameleon.run(5.0, 0.08), chameleon.run(5.0, -0.08), tell("walks");
    chameleon.run(5.0, 0.0, 0.05), chameleon.run(5.0, 0.0, -0.05), tell("sideways");
    chameleon.run(8.0, 0.0, 0.0, 0.5), tell("turns");
  }
  chameleon.run(2.0);  // until it stands
  for (const char* name : {"tall", "low", "level"}) CHECK(ask(name)), chameleon.run(3.0), tell(name);

  Chameleon close(true, false, "{box: {pose: {x: 0.50, y: 0.02}}}");  // 28 cm in front of the middle of the body
  int seen = 0;
  const auto near = close.node->subscribe<srf_engine::msgs::LaserScan>("scan", [&](const srf_engine::msgs::LaserScan& now) { seen = std::abs(now.ranges[0] - 0.23F) < 0.03F; }, srf_engine::QOS_SENSOR_DATA);
  close.run(5.0);
  CHECK_EQ(1, seen);
}

SRF_TEST(it_knows_its_place_on_a_map_that_it_saved_and_loaded) {
  Chameleon chameleon(true, true, "{}", "arena");
  chameleon.run(8.0);
  const auto start = chameleon.body.pose;
  chameleon.run(8.0, 0.04);
  auto& services = chameleon.app->context().services();
  CHECK((services.call<srf_map::SaveMapRequest, srf_map::SaveMapResponse>("map_catalog/save_map", {.map_url = "track"}).result));
  chameleon.run(0.55);  // SLAM tells its map every second, and takes a map with the very same time for its own: not at such a moment
  CHECK((services.call<srf_map::LoadMapRequest, srf_map::LoadMapResponse>("map_catalog/load_map", {"track"}).result == srf_map::LoadMapResponse::RESULT_SUCCESS));
  double at = -1.0;
  const auto tf = chameleon.node->subscribe<srf_engine::msgs::TFMessage>("tf", [&](const srf_engine::msgs::TFMessage& message) {
    for (const auto& one : message.transforms) if (one.child_frame_id == "odom") at = one.header.stamp;
  }, srf_engine::QOS_TF);
  chameleon.run(8.0, 0.04);
  std::printf("  walked %.2f m, map to odom %.1f s ago\n", std::hypot(chameleon.body.pose.x - start.x, chameleon.body.pose.y - start.y), chameleon.node->now() - at);
  CHECK(chameleon.node->now() - at < 1.0);
}

// "Make the map by itself" of the SLAM tab: nobody tells it where to go
// Where the map making often ends: 72 cm between two walls, and the way on is behind it. A whole turn takes 80 cm
SRF_TEST(it_gets_out_of_where_it_cannot_turn) {
  Chameleon chameleon(true, true, "{}\nrobots: {chameleon: {pose: {x: 3.91, y: 2.06, yaw: -1.97}}}", "arena");
  chameleon.run(8.0);
  srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> client(*chameleon.node, srf_nav::NAVIGATE_TO_POSE_ACTION);
  srf_nav::NavigateToPoseGoal goal;
  const double x = 3.2 - 3.91, y = 2.5 - 2.06, yaw = -1.97;  // the map begins where it stands
  goal.pose.header = {chameleon.node->now(), "map"};
  goal.pose.pose.position = {std::cos(yaw) * x + std::sin(yaw) * y, -std::sin(yaw) * x + std::cos(yaw) * y, 0.0}, goal.pose.pose.orientation = srf_engine::math::from_yaw(3.14 - yaw);
  const auto handle = client.send_goal(goal);
  double seconds = 0.0;
  for (; handle->status() == srf_engine::GoalStatus::Accepted && seconds < 120.0; seconds += 1.0) {
    chameleon.run(1.0);
    if (static_cast<int>(seconds) % 5 == 0) std::printf("  %3.0f s: (%.2f, %.2f) %.0f deg\n", seconds, chameleon.body.pose.x, chameleon.body.pose.y, chameleon.body.pose.theta * 57.2958);
  }
  std::printf("  there after %.0f s, wall %.2f s\n", seconds, chameleon.wall_time);
  CHECK(std::hypot(chameleon.body.pose.x - 3.2, chameleon.body.pose.y - 2.5) < 0.25);
  CHECK(seconds < 40.0 && chameleon.wall_time == 0.0);
}

SRF_TEST(mission_it_makes_the_map_of_the_track_by_itself) {
  Chameleon chameleon(true, true, "{}", "arena");
  chameleon.run(8.0);
  const auto start = chameleon.body.pose;
  std::string status;
  double known = 0.0;  // m²
  const auto said = chameleon.node->subscribe<srf_engine::msgs::String>("explore_status", [&](const srf_engine::msgs::String& now) { status = now.data; }, srf_engine::QOS_LATCHED);
  const auto map = chameleon.node->subscribe<srf_engine::msgs::OccupancyGrid>("map", [&](const srf_engine::msgs::OccupancyGrid& grid) {
    known = static_cast<double>(std::count_if(grid.data.begin(), grid.data.end(), [](auto cell) { return cell >= 0 && cell < 50; })) * grid.info.resolution * grid.info.resolution;
  }, srf_engine::QOS_LATCHED);
  srf_engine::ActionClient<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String> client(*chameleon.node, "explore");
  const auto handle = client.send_goal({R"({"max_seconds":3600})"});
  double seconds = 0.0;
  for (; handle->status() == srf_engine::GoalStatus::Accepted && seconds < 1500.0; seconds += 1.0) {
    chameleon.run(1.0);
    if (static_cast<int>(seconds) % 20 == 0) std::printf("  explore %4.0f s: (%.2f, %.2f) %s, %.1f m2\n", seconds, chameleon.body.pose.x, chameleon.body.pose.y, status.c_str(), known), std::fflush(stdout);
  }
  std::printf("  explore: %s after %.0f s, %.1f m2 known, %.1f m from the start\n", status.c_str(), seconds, known, std::hypot(chameleon.body.pose.x - start.x, chameleon.body.pose.y - start.y)), std::fflush(stdout);
  std::printf("  wall %.2f s, %.1f N\n", chameleon.wall_time, chameleon.wall_force);
  CHECK_EQ(std::string("complete"), status);
  CHECK(chameleon.wall_time < 0.5);  // s, of some 150
  CHECK(known > 9.0);  // of the 3.9 x 3.2 m inside the walls
}

SRF_TEST(mission_it_fetches_the_can_from_the_far_end_of_the_track) {
  Chameleon chameleon(true, true, "{}", "arena");
  chameleon.run(8.0);
  const auto start = chameleon.body.pose;  // the map begins here
  const auto* can = chameleon.world.find("can");
  std::string status;
  const auto said = chameleon.node->subscribe<srf_engine::msgs::String>("pick_status", [&](const srf_engine::msgs::String& now) { status = now.data; }, srf_engine::QOS_LATCHED);
  srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> client(*chameleon.node, srf_nav::NAVIGATE_TO_POSE_ACTION);
  double all = 0.0;
  const auto go = [&](const char* what, double x, double y, double yaw) {  // in the world
    srf_nav::NavigateToPoseGoal goal;
    goal.pose.header = {chameleon.node->now(), "map"};
    goal.pose.pose.position = {x - start.x, y - start.y, 0.0}, goal.pose.pose.orientation = srf_engine::math::from_yaw(yaw);
    const auto handle = client.send_goal(goal);
    double seconds = 0.0;
    while (handle->status() == srf_engine::GoalStatus::Accepted && seconds < 600.0) {
      chameleon.run(1.0), seconds += 1.0;
      if (static_cast<int>(seconds) % 20 == 0) std::printf("  %s %3.0f s: (%.2f, %.2f) %.0f deg\n", what, seconds, chameleon.body.pose.x, chameleon.body.pose.y, chameleon.body.pose.theta * 57.2958), std::fflush(stdout);
    }
    const auto at = chameleon.body.pose;
    const double off = std::hypot(at.x - x, at.y - y);
    const auto result = handle->result(1.0);
    const auto* answer = std::any_cast<srf_nav::NavigateToPoseResult>(&result.result);
    const bool there = handle->status() == srf_engine::GoalStatus::Succeeded && answer != nullptr && answer->error_code == srf_nav::NavigateToPoseResult::NONE;
    std::printf("  %s: %s after %.0f s, %.1f cm off\n", what, there ? "there" : "NOT there", seconds, off * 100), std::fflush(stdout);
    all += seconds;
    return there && off < 0.25;
  };
  const auto press = [&](const char* button, const std::string& end) {
    CHECK(chameleon.ask(button).empty());
    double seconds = 0.0;
    for (; seconds < 120.0 && status != end && status.rfind("failed", 0) != 0; seconds += 0.1) chameleon.run(0.1);
    std::printf("  %s: %s after %.0f s\n", button, status.c_str(), seconds), std::fflush(stdout), all += seconds;
    return status == end;
  };
  // To get ready: a map, once. The mission needs only that
  {
    srf_engine::ActionClient<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String> explore(*chameleon.node, "explore");
    const auto handle = explore.send_goal({R"({"max_seconds":1500})"});
    double seconds = 0.0;
    for (; handle->status() == srf_engine::GoalStatus::Accepted && seconds < 1500.0; seconds += 1.0) chameleon.run(1.0);
    CHECK(handle->status() == srf_engine::GoalStatus::Succeeded);
    std::printf("  the map: after %.0f s\n", seconds), std::fflush(stdout), all += seconds;
  }
  CHECK(go("back to the start", start.x, start.y, 0.0));
  const auto saved = chameleon.app->context().services().call<srf_map::SaveMapRequest, srf_map::SaveMapResponse>("map_catalog/save_map", {.map_url = "track"});
  CHECK(saved.result);
  chameleon.run(0.55);  // see above
  // Loaded as with the button in the Map tab: from now on it only looks for its place on it
  const auto loaded = chameleon.app->context().services().call<srf_map::LoadMapRequest, srf_map::LoadMapResponse>("map_catalog/load_map", {"track"});
  CHECK(loaded.result == srf_map::LoadMapResponse::RESULT_SUCCESS);
  chameleon.run(3.0);
  std::printf("  ready after %.0f s\n", all), all = 0.0;
  // The mission: from the start to the far end, take the can, bring it back to the start
  const bool there = go("to the can", 3.35, 2.45, 0.785);
  chameleon.run(3.0);  // the last feet go to their places
  const bool picked = there && press("pick", "holding") && press("stow", "stowed");
  const bool fetched = picked && go("home", start.x, start.y, 0.0);
  CHECK(fetched);
  const auto at = chameleon.body.pose;
  std::printf("  the mission took %.0f s: it is %.1f cm from where it started, the can %.1f cm from its middle and %.1f cm over the plate\n", all, 100 * std::hypot(at.x - start.x, at.y - start.y), 100 * std::hypot(can->pose.x - at.x, can->pose.y - at.y), (can->z - chameleon.height()) * 100);
  CHECK(chameleon.can_in_basket());  // it brought it
  for (const auto& touched : chameleon.touches) std::printf("  touched: %s\n", touched.c_str());
  std::printf("  wall %.2f s, %.1f N\n", chameleon.wall_time, chameleon.wall_force);
  CHECK(chameleon.wall_time < 0.5);
  CHECK(chameleon.touches.empty() && chameleon.most_tilt < 16.0);
}

// A person only holds "forward": over a rail, bricks, a plank and stairs. The last step is too high: it stops before it and says why
SRF_TEST(mission_it_gets_over_everything_on_the_floor_and_refuses_what_is_too_high) {
  Chameleon chameleon(true, true, "{}", "stairs");
  std::string blocked;
  double high = 0.0;
  const auto walk = chameleon.node->subscribe<srf_engine::msgs::DiagnosticArray>("diagnostics", [&](const srf_engine::msgs::DiagnosticArray& now) {
    for (const auto& status : now.status)
      if (status.name == "Walk")
        for (const auto& [key, value] : status.values) key == "blocked" ? void(blocked = value) : key == "step" ? void(high = std::stod(value)) : void();
  });
  chameleon.run(5.0);
  double last = -10.0, top = 0.0, stands = 0.0;
  for (int i = 0; i < 9000 && stands < 5.0; ++i) {
    chameleon.run(0.1, 0.3);
    const auto at = chameleon.body.pose;
    stands = blocked.empty() ? 0.0 : stands + 0.1, top = std::max(top, chameleon.height());
    if (chameleon.node->now() - last < 5.0) continue;
    last = chameleon.node->now();
    std::printf("  %4.0f s at (%.2f, %.2f, %.0f deg), plate %.0f cm, tilt at most %.1f deg, %.2f and %.2f A %s %.2f\n", last, at.x, at.y, at.theta * 57.3, 100 * chameleon.height(), chameleon.most_tilt, chameleon.most_supply[0].first, chameleon.most_supply[1].first, blocked.c_str(), high), std::fflush(stdout);
  }
  std::printf("  it stopped at x %.2f: %s, %.2f m high\n", chameleon.body.pose.x, blocked.c_str(), high);
  CHECK(chameleon.body.pose.x > 5.3 && chameleon.body.pose.x < 5.9 && top > 0.30);  // it was on the landing, and is in front of the last one
  CHECK(blocked == "step" && std::abs(high - 0.20) < 0.02);
  CHECK(chameleon.most_tilt < 16.0);
}
