// 주행 관측: samples.json 의 원본값 → 관측 → 행동 이 파이썬과 같다. RlNavController: 끄면 RPP, 켜도 정책 · 센서가 없으면 RPP — 까닭은 diagnostics 에
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>

#include "controllers/rl_nav_controller.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "test_framework.hpp"

namespace {
void set(srf_engine::Node& node, const std::string& name, const srf_engine::ParamValue& value) {
  using namespace srf_engine::msgs::rcl_interfaces;
  SetParametersRequest request;
  request.parameters.push_back({name, srf_engine::parameter_value_message(value)});
  const auto response = node.call_service<SetParametersRequest, SetParametersResponse>(node.name() + "/set_parameters", request);
  CHECK(response.results.size() == 1 && response.results[0].successful);
}

srf_engine::Json samples() {
  std::ostringstream text;
  text << std::ifstream(std::string(RL_RECYCLING_FIXTURES) + "/nav/samples.json").rdbuf();
  return srf_engine::Json::parse(text.str()).value();
}

rl_recycling::NavSensors sensors_of(const srf_engine::Json& raw) {
  const auto number = [](const srf_engine::Json& list, std::size_t i) { return list.as_array().at(i).as_double(); };
  rl_recycling::NavSensors s;
  s.pose = {number(raw["pose"], 0), number(raw["pose"], 1), number(raw["pose"], 2)};
  for (const auto& p : raw["path"].as_array()) s.path.push_back({number(p, 0), number(p, 1), 0.0});
  s.path.back().yaw = number(raw["goal"], 2);
  for (const auto& r : raw["scan"].as_array()) s.ranges.push_back(r.is_number() ? static_cast<float>(r.as_double()) : std::numeric_limits<float>::infinity());
  s.velocity = {number(raw["odom"], 0), number(raw["odom"], 1)};
  s.gyro = raw["imu"].as_double();
  for (std::size_t i = 0; i < 4; ++i) s.previous_action[i] = static_cast<float>(number(raw["previous_actions"].as_array().at(i / 2), i % 2));
  s.holding = raw["holding"].as_bool();
  return s;
}
}  // namespace

SRF_TEST(nav_observation_matches_the_training_samples) {
  const auto list = samples();
  CHECK(list.as_array().size() >= 10);
  rl_recycling::PolicyFolder policy;
  [[maybe_unused]] const auto error = policy.load(std::string(RL_RECYCLING_FIXTURES) + "/nav", rl_recycling::nav_spec());
#ifdef RL_RECYCLING_HAS_ONNXRUNTIME
  CHECK_EQ(std::string(), error);
#endif
  for (const auto& sample : list.as_array()) {
    const auto got = rl_recycling::nav_observation(sensors_of(sample["raw"]));
    const auto& wanted = sample["observation"].as_array();
    CHECK_EQ(wanted.size(), got.size());
    for (std::size_t i = 0; i < std::min(wanted.size(), got.size()); ++i) CHECK_NEAR(wanted[i].as_double(), got[i], 1e-4);
    if (!policy.loaded()) continue;
    const auto action = policy.run(got);
    for (std::size_t i = 0; i < 2; ++i) CHECK_NEAR(sample["action"].as_array().at(i).as_double(), action.at(i), 1e-3);
  }
}

#ifdef RL_RECYCLING_HAS_ONNXRUNTIME
SRF_TEST(rl_nav_controller_runs_the_policy_at_10_hz) {
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  time->advance(1.0);
  srf_engine::Node node(context, "controller", {{"FollowPath.use_collision_detection", false}, {"FollowPath.enable", true},
                                                {"FollowPath.policy_folder", std::string(RL_RECYCLING_FIXTURES) + "/nav"}});
  rl_recycling::RlNavController controller;
  controller.configure(node, "FollowPath");
  srf_nav::RegulatedPurePursuitController rpp;
  srf_engine::Node plain(context, "plain", {{"FollowPath.use_collision_detection", false}});
  rpp.configure(plain, "FollowPath");
  const auto list = samples();
  const auto& sample = list.as_array().at(0);  // 처음: 앞 행동 0
  const auto s = sensors_of(sample["raw"]);
  const srf_nav::Costmap costmap;
  const auto drive = [&] { return controller.compute_velocity_commands(s.pose, s.velocity, s.path, costmap, 0.02); };
  CHECK_NEAR(rpp.compute_velocity_commands(s.pose, s.velocity, s.path, costmap, 0.02).angular, drive().angular, 1e-9);  // 센서가 아직 없다 → RPP
  const auto sense = [&] {
    srf_engine::msgs::LaserScan scan;
    scan.ranges = s.ranges;
    node.publish("scan", scan, srf_engine::QOS_SENSOR_DATA);
    srf_engine::msgs::Imu imu;
    imu.angular_velocity.z = s.gyro;
    node.publish("imu", imu, srf_engine::QOS_SENSOR_DATA);
    srf_engine::msgs::JointState joints;
    joints.name = {"gripper_left_joint"};
    joints.effort = {s.holding ? 0.6 : 0.0};
    node.publish("joint_states", joints, srf_engine::QOS_SENSOR_DATA);
  };
  sense();
  const auto first = drive();
  CHECK_NEAR(sample["action"].as_array().at(0).as_double(), first.linear, 1e-3);
  CHECK_NEAR(sample["action"].as_array().at(1).as_double(), first.angular, 1e-3);
  time->advance(0.05);
  CHECK_NEAR(first.angular, drive().angular, 1e-12);  // 0.1 s 가 안 됐다: 앞 행동 그대로
  CHECK_NEAR(first.linear, drive().linear, 1e-12);
  time->advance(0.4);
  CHECK_NEAR(rpp.compute_velocity_commands(s.pose, s.velocity, s.path, costmap, 0.02).angular, drive().angular, 1e-9);  // scan 이 끊겼다 → RPP
  // 누가 얼마나 몰았나: 정책 3 틱 (0.02 s 씩), RPP 2 틱 — 센서가 오기 전 · 끊긴 뒤, 두 번 넘겼다
  std::map<std::string, std::string> values;
  node.subscribe<srf_engine::msgs::DiagnosticArray>("diagnostics", [&](const srf_engine::msgs::DiagnosticArray& message) {
    for (const auto& one : message.status)
      if (one.hardware_id == "rl_nav_controller")
        for (const auto& kv : one.values) values[kv.key] = kv.value;
  });
  time->advance(1.1);
  CHECK_NEAR(0.06, std::stod(values.at("policy_s")), 1e-9);
  CHECK_NEAR(0.04, std::stod(values.at("handover_s")), 1e-9);
  CHECK_EQ(std::string("2"), values.at("handover_events"));
  CHECK_EQ(std::string("scan 이 안 온다"), values.at("last_handover"));
}
#endif

SRF_TEST(rl_nav_controller_hands_over_to_rpp) {
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  srf_engine::Node node(context, "controller", {{"FollowPath.use_collision_detection", false}, {"Plain.use_collision_detection", false}});
  srf_engine::msgs::DiagnosticStatus status;
  node.subscribe<srf_engine::msgs::DiagnosticArray>("diagnostics", [&](const srf_engine::msgs::DiagnosticArray& message) {
    for (const auto& s : message.status)
      if (s.hardware_id == "rl_nav_controller") status = s;
  });
  rl_recycling::RlNavController controller;
  controller.configure(node, "FollowPath");
  srf_nav::RegulatedPurePursuitController rpp;
  rpp.configure(node, "Plain");

  const std::vector<srf_nav::Pose2> path{{0.0, 0.0, 0.0}, {0.3, 0.1, 0.0}, {0.6, 0.3, 0.0}, {1.0, 0.5, 0.0}};
  const srf_nav::Costmap costmap;
  const auto same_as_rpp = [&] {
    const auto a = controller.compute_velocity_commands({}, {0.1, 0.0}, path, costmap, 0.02), b = rpp.compute_velocity_commands({}, {0.1, 0.0}, path, costmap, 0.02);
    CHECK_NEAR(b.linear, a.linear, 1e-12);
    CHECK_NEAR(b.angular, a.angular, 1e-12);
    CHECK(a.linear > 0.0);
    time->advance(1.1);
  };
  same_as_rpp();
  CHECK_EQ(std::string("RPP: 꺼짐"), status.message);
  set(node, "FollowPath.enable", true);
  same_as_rpp();
  CHECK(status.message.find("policy_folder 가 비었다") != std::string::npos);
  CHECK_EQ(1, static_cast<int>(status.level));
  set(node, "FollowPath.policy_folder", std::string(RL_RECYCLING_FIXTURES) + "/pick");  // 집기 정책은 안 받는다
  same_as_rpp();
  CHECK(status.message.find("task") != std::string::npos);
  set(node, "FollowPath.enable", false);
  same_as_rpp();
  CHECK_EQ(std::string("RPP: 꺼짐"), status.message);
}
