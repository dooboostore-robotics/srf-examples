// 물리 시뮬 (두 로봇 · 같은 Engine): 토크 끄기, 따라가기 오차 · 지연, 집기, 바퀴 어긋남, 녹화 → 되틀기
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <thread>
#include <vector>

#include "replay.hpp"
#include "srf_tf/tf_topics.hpp"
#include "test_framework.hpp"
#include "trial.hpp"

using namespace physical_ai::sim;

namespace {
constexpr double kDegree = 3.14159265358979323846 / 180.0;
SimulationOptions floor_only() {
  SimulationOptions options;
  options.desk = false;
  return options;
}
}  // namespace

// 토크를 끈 팔은 손을 놓으면 처지고, 다시 켜면 그 자리를 지킨다 (켜기 전의 명령으로 돌아가지 않는다)
SRF_TEST(limp_arm_sags_and_torque_on_holds_where_it_is) {
  Simulation sim(floor_only());
  sim.run(1.0);
  Operator person(sim, {}, false, false);
  while (!person.done()) sim.step(), person.step();
  const auto held = sim.leader().body->arm_state().position;
  CHECK_NEAR(Operator::kHome[1], held[1], 0.05);
  person.let_go();
  sim.run(1.0);
  const auto fallen = sim.leader().body->arm_state().position;
  CHECK(std::abs(fallen[1] - held[1]) > 0.3);
  CHECK(Simulation::set(sim.leader(), "arm/set_torque", true).success);
  sim.run(1.5);
  const auto caught = sim.leader().body->arm_state().position;
  CHECK_NEAR(fallen[1], caught[1], 0.1);
  CHECK_NEAR(fallen[2], caught[2], 0.1);
}

// 바퀴 토크: 켜진 채로는 밀어도 거의 안 가고, 끄면 굴러간다. 0 속도 명령이 계속 와도 켜지지 않는다
SRF_TEST(wheel_torque_off_lets_the_robot_roll) {
  for (const bool torque : {true, false}) {
    Simulation sim(floor_only());
    sim.run(1.0);
    CHECK(Simulation::set(sim.leader(), "wheel/set_torque", torque).success);
    const auto start = sim.leader().body->pose;
    const double wheel = sim.leader().body->left_position();
    for (int i = 0; i < 300; ++i) {
      Hand hand;
      hand.base = srf_engine::msgs::Pose2D{start.x + 0.001 * i / 3.0, start.y, start.theta};  // 0.033 m/s, 약하게
      sim.leader().body->guide(hand);
      sim.step();
    }
    const double rolled = (sim.leader().body->left_position() - wheel) * 0.033;
    if (torque) CHECK(rolled < 0.04);
    else CHECK_NEAR(sim.leader().body->pose.x - start.x, rolled, 0.005);
    if (!torque) CHECK(rolled > 0.08);
  }
}

// (f) 따라가기를 꺼도 팔로워 팔은 떨어지지 않는다
SRF_TEST(follower_arm_stays_up_after_disabling) {
  Simulation sim(floor_only());
  sim.run(1.0);
  Operator person(sim, {}, true, false);
  while (!person.done()) sim.step(), person.step();
  CHECK(person.error().empty());
  for (int i = 0; i < 100; ++i) sim.step(), person.step();  // 늦은 만큼 마저 온다
  const auto before = sim.follower().body->arm_state().position;
  CHECK_NEAR(Operator::kHome[1], before[1], 0.1);  // 실제로 들고 있다
  CHECK(Simulation::set(sim.follower(), "leader_follower/enable_arm", false).success);
  person.let_go();  // 리더는 떨어진다 — 팔로워가 따라 떨어지면 안 된다
  sim.run(3.0);
  const auto after = sim.follower().body->arm_state().position;
  for (std::size_t j = 0; j < 4; ++j) CHECK_NEAR(before[j], after[j], 0.02);
  CHECK(sim.follower().opencr->arm_torque() == std::optional<bool>(true));
  CHECK(std::abs(sim.leader().body->arm_state().position[1] - before[1]) > 0.3);
}

// 토크를 안 끄고는 켤 수 없다 (실제 서비스 · 실제 장치 상태로)
SRF_TEST(simulated_leader_with_torque_on_is_refused) {
  Simulation sim(floor_only());
  sim.run(1.0);
  for (const char* service : {"leader_follower/enable_arm", "leader_follower/enable_base"}) {
    const auto r = Simulation::set(sim.follower(), service, true);
    CHECK(!r.success);
    CHECK(r.message.find("켜져") != std::string::npos);
  }
}

SRF_TEST(arm_pick_follows_and_lifts) {
  const Trial t = run_pick(1, Pick::Arm);
  CHECK(t.error.empty());
  CHECK(t.picked);
  for (std::size_t j = 1; j < 4; ++j) {
    CHECK(t.tracking.error(j).median < 2.5 * kDegree);
    CHECK(t.tracking.error(j).p95 < 14.0 * kDegree);
    CHECK(t.tracking.lag(j) >= 3 && t.tracking.lag(j) <= 25);  // 30 ~ 250 ms — 0 이면 재는 법을 의심한다
  }
}

SRF_TEST(approach_and_pick_when_the_operator_looks) {
  const Trial t = run_pick(1, Pick::Look);
  CHECK(t.error.empty());
  CHECK(t.picked);
}

// 바퀴는 위치를 맞추지 않아 어긋난다. 그래도 크게 어긋나면 (부호 · 바퀴 반지름이 틀렸다) 잡는다
SRF_TEST(base_follows_the_leader_speed) {
  const Trial straight = run_drive(1, 1.0, 0.0);
  CHECK(straight.error.empty());
  CHECK_NEAR(1.0, straight.leader_moved.x, 0.03);
  CHECK(std::abs(straight.drift.x) < 0.06);
  CHECK(std::abs(straight.drift.y) < 0.02);
  CHECK_NEAR(straight.leader_odom.x, straight.commanded_distance, 0.01);  // 노드는 바퀴가 잰 거리를 그대로 명령한다
  const Trial turn = run_drive(1, 0.0, 90.0 * kDegree);
  CHECK_NEAR(90.0 * kDegree, turn.leader_moved.theta, 4.0 * kDegree);
  CHECK(std::abs(turn.drift.yaw) < 12.0 * kDegree);
}

SRF_TEST(recording_replays_and_the_tool_sees_a_difference) {
  const auto bag = std::filesystem::temp_directory_path() / ("physical_ai_test_" + std::to_string(::getpid()) + ".mcap");
  SimulationOptions options;
  options.record = bag.string();
  const Trial t = run_pick(2, Pick::Look, options);
  CHECK(t.picked);
  const ReplayReport same = replay(bag.string());
  CHECK(same.arm_commands > 500);
  CHECK(same.base_commands > 500);
  for (const auto& [name, s] : same.position) CHECK(s.p95 < (name == "gripper_left_joint" ? 0.004 : 1.5 * kDegree));
  CHECK_NEAR(same.recorded_moved.x, same.simulated_moved.x, 0.02);
  const ReplayReport late = replay(bag.string(), {}, 0.1);  // 명령을 0.1 s 늦게 준 로봇
  CHECK(late.position.at("joint2").p95 > same.position.at("joint2").p95 + 2.0 * kDegree);
  CHECK(late.wheel_velocity.at("wheel_left_joint").p95 > same.wheel_velocity.at("wheel_left_joint").p95);
  std::printf("%s", same.text().c_str());
  std::filesystem::remove(bag);
  CHECK_THROWS_AS(replay("/nonexistent.mcap"), std::runtime_error);
}

SRF_TEST(wrist_camera_rides_on_the_arm) {
  SimulationOptions options;
  options.with_leader = false, options.wrist_camera = true;
  Simulation simulation(options);
  auto& topics = simulation.follower().app->context().topics();
  std::atomic<int> color{0}, depth{0}, points{0};
  auto a = topics.subscribe<srf_engine::msgs::Image>("camera/color/image_raw", [&](const auto&) { ++color; }, srf_engine::QOS_SENSOR_DATA);
  auto b = topics.subscribe<srf_engine::msgs::Image>("camera/depth/image_rect_raw", [&](const auto&) { ++depth; }, srf_engine::QOS_SENSOR_DATA);
  auto c = topics.subscribe<srf_engine::msgs::PointCloud2>("camera/depth/color/points", [&](const auto& m) { points = std::max<int>(points, static_cast<int>(m.width * m.height)); }, srf_engine::QOS_SENSOR_DATA);
  srf_tf::Buffer buffer;
  srf_engine::Node node(simulation.follower().app->context(), "test");
  srf_tf::TransformListener listener(buffer, node);
  for (int i = 0; i < 300; ++i) simulation.step(), std::this_thread::sleep_for(std::chrono::milliseconds(5));  // 그리는 스레드가 따로 돈다
  const auto low = buffer.lookup_transform("base_footprint", "camera_color_optical_frame").transform.translation;
  topics.publish("arm_joint_command", arm_command({0.6, -0.8, 0.6, 0.3, 0.0}), srf_engine::QOS_COMMAND);
  for (int i = 0; i < 300; ++i) simulation.step(), std::this_thread::sleep_for(std::chrono::milliseconds(2));
  const auto moved = buffer.lookup_transform("base_footprint", "camera_color_optical_frame").transform.translation;
  CHECK(color > 0), CHECK(depth > 0), CHECK(points > 1000);
  CHECK(std::hypot(moved.x - low.x, moved.y - low.y, moved.z - low.z) > 0.05);
  std::vector<srf_simulator::render::Instance> seen;  // 카메라가 보는 월드에 URDF 의 표시용 빨간 상자 (end_effector_link) 가 없다
  simulation.world().add_render_instances(seen);
  CHECK(std::none_of(seen.begin(), seen.end(), [](const auto& one) { return one.material.color[0] > 0.7F && one.material.color[1] < 0.05F && one.material.color[2] < 0.05F; }));
}
