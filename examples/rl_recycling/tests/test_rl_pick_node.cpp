// RlPickNode: 끄면 다 넘긴다 · 켜면 내리기 하나만 가로챈다 · 막을 것은 막는다 (가짜 move_group · 가짜 arm_servo)
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "nodes/rl_pick/rl_pick_node.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_engine/util/strings.hpp"
#include "test_framework.hpp"

namespace {
using Pick = rl_recycling::RlPickNode;
using srf_engine::msgs::JointState;

struct Bench {
  srf_engine::Context context{[] {
    srf_engine::Context::Options options;
    options.executor_threads = 4;
    return options;
  }()};
  srf_engine::Node robot{context, "robot"};
  Pick::Joints joints{0.0, -0.6, 0.3, 1.2};  // robot 의 strand 에서만 바뀐다
  std::atomic<int> base_goals{0};
  std::atomic<bool> talking{true}, stuck{false};
  srf_engine::ActionServer<Pick::Goal, Pick::Feedback, Pick::Result> base{robot, "move_action_base", [this](auto&) { return ++base_goals, Pick::Result{}; }};
  Pick pick{context, "rl_pick", {{"release_time", 0.05}, {"descend_speed", 0.4}, {"joint_state_timeout", 0.2}}, RL_RECYCLING_URDF, RL_RECYCLING_SRDF};
  srf_engine::ActionClient<Pick::Goal, Pick::Feedback, Pick::Result> client{context, srf_manipulation::MOVE_ACTION};

  Bench() {
    robot.subscribe<JointState>("arm_servo/joint_target", [this](const JointState& m) { if (!stuck) std::copy(m.position.begin(), m.position.end(), joints.begin()); });
    robot.create_timer(0.02, [this] {
      if (!talking) return;
      JointState state;
      state.name = {"joint1", "joint2", "joint3", "joint4"};
      state.position.assign(joints.begin(), joints.end());
      robot.publish("joint_states", state);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
  ~Bench() { robot.shutdown(); }
  void enable(bool on) {
    using namespace srf_engine::msgs::rcl_interfaces;
    SetParametersRequest request;
    request.parameters.push_back({"enable", srf_engine::parameter_value_message(on)});
    CHECK((robot.call_service<SetParametersRequest, SetParametersResponse>("rl_pick/set_parameters", request).results.at(0).successful));
  }
  Pick::Result send(double z, double grip, double pitch_deg = 60.0) {
    Pick::Goal goal;
    goal.target_pose.header.frame_id = "base_link";
    goal.target_pose.pose.position = {0.17, 0.0, z};
    goal.target_pose.pose.orientation = srf_engine::math::from_rpy(0.0, pitch_deg * 3.14159265 / 180.0, 0.0);
    goal.cartesian = false;
    goal.grip = grip;
    const auto result = client.send_goal(goal)->result(10.0);
    const auto* value = std::any_cast<Pick::Result>(&result.result);
    CHECK(value != nullptr);
    return value ? *value : Pick::Result{};
  }
};
}  // namespace

SRF_TEST(rl_pick_passes_everything_when_off) {
  Bench bench;
  const auto before = bench.joints;
  CHECK_EQ(0, bench.send(0.10, 0.0175).error_code);
  CHECK_EQ(0, bench.send(0.02, -1.0).error_code);
  CHECK_EQ(2, bench.base_goals.load());
  CHECK(before == bench.joints);
}

SRF_TEST(rl_pick_takes_only_the_descent) {
  Bench bench;
  bench.enable(true);
  CHECK_EQ(0, bench.send(0.10, 0.0175).error_code);
  const auto down = bench.send(0.02, -1.0);
  CHECK_EQ(std::string(), down.error_msg);
  CHECK_EQ(1, bench.base_goals.load());
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  CHECK(bench.joints[1] != -0.6);  // 목표에 왔나는 노드가 스스로 본다 (joint_states 로)
  CHECK_EQ(0, bench.send(0.10, -1.0).error_code);     // 들기는 넘긴다
  CHECK_EQ(0, bench.send(0.10, -0.010).error_code);   // 집게를 닫고 위로 (치우기) 뒤의 내리기는 안 건드린다
  CHECK_EQ(0, bench.send(0.02, -1.0).error_code);
  CHECK_EQ(4, bench.base_goals.load());
}

SRF_TEST(rl_pick_stops_when_joint_states_are_stale_and_takes_the_retry) {
  Bench bench;
  bench.enable(true);
  CHECK_EQ(0, bench.send(0.10, 0.0175).error_code);
  bench.talking = false;
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK_EQ(Pick::Result::CONTROLLER_FAILED, bench.send(0.02, -1.0).error_code);
  bench.talking = true;
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  CHECK_EQ(0, bench.send(0.02, -1.0, 55.0).error_code);  // 미션이 다른 손목 각으로 다시 보낸 것
  CHECK_EQ(1, bench.base_goals.load());
}

// 내리기는 move_group 을 안 거친다: 정지 토픽 (팔 멈추기 · E-STOP) 을 스스로 듣고 그 자리에 선다
SRF_TEST(rl_pick_descent_ends_at_the_stop_event) {
  Bench bench;
  bench.enable(true);
  CHECK_EQ(0, bench.send(0.10, 0.0175).error_code);
  std::thread stop([&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    bench.robot.publish("trajectory_execution_event", srf_engine::msgs::String{"stop"});
  });
  const auto down = bench.send(0.02, -1.0);
  stop.join();
  CHECK_EQ(Pick::Result::CANCELLED, down.error_code);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto held = bench.joints;
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK(held == bench.joints);
  CHECK_EQ(1, bench.base_goals.load());
}

SRF_TEST(rl_pick_fails_when_the_arm_does_not_follow) {
  Bench bench;
  bench.enable(true);
  CHECK_EQ(0, bench.send(0.10, 0.0175).error_code);
  bench.stuck = true;
  const auto result = bench.send(0.02, -1.0);
  CHECK_EQ(Pick::Result::CONTROLLER_FAILED, result.error_code);
  CHECK(result.error_msg.find("떨어져 섰다") != std::string::npos);
}

SRF_TEST(rl_pick_blocks_floor_self_collision_and_limits) {
  Bench bench;
  CHECK_EQ(std::string(), bench.pick.blocked({0.0, -0.6, 0.3, 1.2}));
  CHECK(!bench.pick.blocked({0.0, 0.0, 0.0, 3.0}).empty());                // 한도
  CHECK(bench.pick.blocked({0.0, 1.45, 0.3, 0.6}).find("바닥") != std::string::npos);
  CHECK(bench.pick.blocked({3.1, -1.4, 1.35, 1.9}).find("부딪힌다") != std::string::npos);
}
