// robot_status: arm/stop (팔 멈추기) 이 바로 낸 팔 명령도 끊는다
#include <atomic>
#include <chrono>
#include <thread>

#include "nodes/status/robot_status_node.hpp"
#include "opencr_srf/hardware/opencr_base_hardware.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/qos.hpp"
#include "srf_mux/nodes/joint_state_mux_node.hpp"
#include "test_framework.hpp"

namespace {
class FakeOpenCr final : public opencr_srf::OpenCrBaseHardware {  // 팔이 joint1 0.3 에 있다
 public:
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  void send_wheels(const srf_engine::msgs::Twist&) override {}
  void send_arm(const std::array<double, 5>&) override {}
  void send_arm_torque(bool) override {}
  void send_wheel_torque(bool) override {}
  [[nodiscard]] std::optional<bool> arm_torque() const override { return true; }
  [[nodiscard]] std::optional<bool> wheel_torque() const override { return true; }
  void buzzer(int, int) override {}
  void send_arm_reboot(const std::array<bool, 5>&) override {}
  void tick() override {}
  [[nodiscard]] std::optional<srf_engine::msgs::Imu> consume_imu() override { return std::nullopt; }
  [[nodiscard]] opencr_srf::ArmStatus arm_status() const override {
    opencr_srf::ArmStatus arm;
    arm.position = {0.3, 0.0, 0.0, 0.0, 0.01};
    arm.present = true;
    return arm;
  }
  [[nodiscard]] double left_position() const override { return 0.0; }
  [[nodiscard]] double right_position() const override { return 0.0; }
  [[nodiscard]] double left_velocity() const override { return 0.0; }
  [[nodiscard]] double right_velocity() const override { return 0.0; }
  [[nodiscard]] std::optional<opencr_srf::BoardStatus> status() const override { return std::nullopt; }
  [[nodiscard]] double status_age() const override { return 0.0; }
  [[nodiscard]] std::uint64_t error_count() const override { return 0; }
  [[nodiscard]] std::uint64_t bad_lines() const override { return 0; }
  [[nodiscard]] std::string last_error() const override { return {}; }
  [[nodiscard]] const std::string& port() const override { return port_; }

 private:
  std::string port_ = "fake";
};
}  // namespace

SRF_TEST(arm_stop_replaces_a_direct_command_and_holds_off_late_ones) {
  using srf_engine::msgs::JointState;
  srf_engine::Context context;
  FakeOpenCr opencr;
  rl_recycling::RobotStatusNode status(context, opencr, nullptr);
  srf_mux::JointStateMuxNode mux(context, "joint_state_mux");
  srf_engine::Node robot(context, "robot");
  std::atomic<double> joint1{0.0};
  std::atomic<std::size_t> joints{0};
  robot.subscribe<JointState>("arm_joint_command", [&](const JointState& m) { joints = m.name.size(), joint1 = m.position.at(0); }, srf_engine::QOS_COMMAND);
  const auto far = [&] {  // 미션 · VLA 가 내는 먼 목표
    JointState m;
    m.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
    m.position = {2.0, 0.0, 0.0, 0.0, -0.01};
    robot.publish("arm_joint_command_mission", m);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  };
  far();
  CHECK_NEAR(2.0, joint1.load(), 1e-9);
  CHECK((robot.call_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>("arm/stop", {}).success));
  for (int k = 0; k < 20; ++k) far();  // 멈춤을 늦게 들은 것 (1 s 동안)
  CHECK_NEAR(0.3, joint1.load(), 1e-9);
  CHECK_EQ(std::size_t{4}, joints.load());  // 그리퍼는 마지막 명령 그대로 — 쥔 것을 놓치지 않게
}

// 로봇 둘이 이어져 있어도 (중계) 멈춤은 그 로봇만: 옆 로봇의 mux 는 teleop 자리 (100) 로 받으면 이 로봇의 자세로 팔을 움직인다
SRF_TEST(arm_stop_does_not_reach_the_other_robots_mux) {
  using srf_engine::msgs::JointState;
  const auto options = [](const std::string& name, std::vector<srf_engine::net::PeerServer> servers) {
    srf_engine::Context::Options out;
    out.executor_threads = 4;  // 앱처럼 (0 이면 받은 콜백이 낸 것에도 대상이 묻어간다)
    out.network.name = name;
    out.network.host = "127.0.0.1";
    out.network.port = 0;
    out.network.announce = false;
    out.network.security = false;
    out.network.relay.enabled = true;
    out.network.servers = std::move(servers);
    return out;
  };
  srf_engine::Context mine(options("robot_a", {}));
  srf_engine::Context other(options("robot_b", {"127.0.0.1:" + std::to_string(mine.peer_network()->port())}));
  FakeOpenCr opencr;
  rl_recycling::RobotStatusNode status(mine, opencr, nullptr);
  srf_mux::JointStateMuxNode other_mux(other, "joint_state_mux");
  srf_engine::Node robot(mine, "robot"), watch(other, "watch");
  std::atomic<int> got{0};
  watch.subscribe<JointState>("arm_joint_command_teleop", [&](const JointState&) { ++got; }, srf_engine::QOS_KEEP_ALL);
  JointState hand;
  hand.name = {"joint1"};
  hand.position = {0.1};
  for (int k = 0; k < 250 && got == 0; ++k) {  // 대상 없이 낸 것은 닿는다 = 둘이 이어졌다
    robot.publish("arm_joint_command_teleop", hand, srf_engine::QOS_COMMAND);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  CHECK(got > 0);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  got = 0;
  CHECK((robot.call_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>("arm/stop", {}).success));
  std::this_thread::sleep_for(std::chrono::milliseconds(1800));  // 붙잡는 1.5 s 가 지날 때까지
  CHECK_EQ(0, got.load());
}
