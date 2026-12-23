// LeaderFollowerNode 의 안전 규칙 (a)–(f) 와 바퀴. 리더는 손으로 쓴 메시지, 팔로워 관절은 명령을 그대로 따라오는 가짜 — 물리 시뮬은 test_simulation.cpp
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "engine/nodes/leader_follower/leader_follower_node.hpp"
#include "engine/nodes/torque/torque_node.hpp"
#include "engine/robot_config.hpp"
#include "srf_engine/time/time.hpp"
#include "test_framework.hpp"

namespace {
using namespace srf_engine::msgs;

const std::vector<std::string> kArm{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};

struct Bench {
  std::shared_ptr<srf_engine::SimulatedTimeSource> time = std::make_shared<srf_engine::SimulatedTimeSource>(10.0);
  std::unique_ptr<srf_engine::Context> leader, follower;
  std::unique_ptr<physical_ai::LeaderFollowerNode> node;
  // 리더가 내는 것
  std::vector<double> joints{0.0, 0.0, 0.0, 0.0, 0.010};
  double left = 0.0, right = 0.0;  // 바퀴 속도 (rad/s)
  std::string arm_torque = "off", wheel_torque = "off";
  bool alive = true;
  // 팔로워
  std::vector<double> measured{0.0, 0.0, 0.0, 0.0, 0.010};
  bool stuck = false;  // 팔로워 관절이 명령을 따라오지 않는다
  std::string own_torque = "on";
  std::vector<std::vector<double>> commands;
  std::vector<Twist> twists;
  std::string state;

  explicit Bench(std::map<std::string, srf_engine::ParamValue> parameters = {}) {
    const auto context = [this](const char* name) {
      srf_engine::Context::Options options;
      options.name = name;
      options.time_source = time;
      return std::make_unique<srf_engine::Context>(options);
    };
    leader = context("leader"), follower = context("follower");
    follower->topics().subscribe<JointState>("arm_joint_command", [this](const JointState& m) {
      CHECK(m.name == kArm);
      commands.push_back(m.position);
      if (!stuck) measured = m.position;
    });
    follower->topics().subscribe<Twist>("cmd_vel_leader", [this](const Twist& m) { twists.push_back(m); });
    follower->topics().subscribe<String>("leader_follower/state", [this](const String& m) { state = m.data; }, srf_engine::QOS_LATCHED);
    node = std::make_unique<physical_ai::LeaderFollowerNode>(*follower, *leader, "leader_follower", std::move(parameters));
  }
  ~Bench() { node.reset(); }

  void step() {  // 0.01 s
    if (alive) {
      JointState m;
      m.name = kArm, m.position = joints, m.velocity.assign(5, 0.0);
      m.name.insert(m.name.end(), {"wheel_left_joint", "wheel_right_joint"});
      m.position.insert(m.position.end(), {0.0, 0.0}), m.velocity.insert(m.velocity.end(), {left, right});
      leader->topics().publish("joint_states", m);
      leader->topics().publish("arm/torque_state", String{arm_torque}, physical_ai::QOS_TORQUE_STATE);
      leader->topics().publish("wheel/torque_state", String{wheel_torque}, physical_ai::QOS_TORQUE_STATE);
    }
    JointState own;
    own.name = kArm, own.position = measured;
    follower->topics().publish("joint_states", own);
    follower->topics().publish("arm/torque_state", String{own_torque}, physical_ai::QOS_TORQUE_STATE);
    follower->topics().publish("wheel/torque_state", String{own_torque}, physical_ai::QOS_TORQUE_STATE);
    time->advance(0.01);
  }
  void run(double seconds) { for (int i = 0; i < static_cast<int>(seconds * 100 + 0.5); ++i) step(); }
  SetBoolResponse set(const std::string& service, bool on) { return follower->services().call<SetBoolRequest, SetBoolResponse>("leader_follower/" + service, {on}); }
  [[nodiscard]] bool arm_is(const std::string& name) const { return state.find("\"arm\":\"" + name + "\"") != std::string::npos; }
  [[nodiscard]] bool base_is(const std::string& name) const { return state.find("\"base\":\"" + name + "\"") != std::string::npos; }
  // from 번째부터 이어진 두 명령 사이의 가장 빠른 관절 속도 (rad/s)
  [[nodiscard]] double fastest(std::size_t from, std::size_t joint) const {
    double out = 0.0;
    for (std::size_t i = from + 1; i < commands.size(); ++i) out = std::max(out, std::abs(commands[i][joint] - commands[i - 1][joint]) / 0.01);
    return out;
  }
  void drive(double linear, double angular) { left = (linear - angular * 0.287 / 2) / 0.033, right = (linear + angular * 0.287 / 2) / 0.033; }
};
}  // namespace

// (a) 켜면 리더 자세로 천천히 간 뒤에만 1:1
SRF_TEST(arm_aligns_slowly_before_following) {
  Bench b;
  b.joints = {0.6, -0.9, 0.3, 0.5, 0.015};
  b.run(0.5);
  CHECK(b.set("enable_arm", true).success);
  b.run(1.0);
  CHECK(b.arm_is("align"));
  CHECK_NEAR(0.3, b.fastest(0, 1), 0.01);  // align_speed
  CHECK(std::abs(b.commands.back()[1]) < 0.35);
  CHECK(std::abs(b.commands.front()[1]) < 0.01);  // 자기 자세에서 시작한다 — 튀지 않는다
  b.run(3.0);
  CHECK(b.arm_is("follow"));
  CHECK_NEAR(-0.9, b.commands.back()[1], 1e-6);
  // 이제 1:1: 리더가 1 rad/s 로 움직이면 한 걸음 안에 붙는다
  const std::size_t from = b.commands.size();
  for (int i = 0; i < 50; ++i) b.joints[1] += 0.01, b.step();
  CHECK_NEAR(b.joints[1], b.commands.back()[1], 0.011);
  CHECK_NEAR(1.0, b.fastest(from, 1), 0.02);
}

// (a) 팔로워가 실제로 와 있지 않으면 (걸렸다 · 힘이 모자란다) 1:1 로 넘어가지 않는다
SRF_TEST(arm_keeps_aligning_while_the_follower_is_not_there) {
  Bench b;
  b.stuck = true;
  b.joints[1] = -0.9;
  b.run(0.5);
  CHECK(b.set("enable_arm", true).success);
  b.run(6.0);
  CHECK(b.arm_is("align"));
}

// (b) 관절 한계 · 속도 한계
SRF_TEST(arm_respects_joint_and_speed_limits) {
  Bench b;
  b.run(0.3);
  CHECK(b.set("enable_arm", true).success);
  b.run(0.5);
  CHECK(b.arm_is("follow"));
  const std::size_t from = b.commands.size();
  b.joints = {9.0, -9.0, 9.0, -9.0, 0.5};  // 한 번에 멀리
  b.run(0.5);
  for (std::size_t j = 0; j < 4; ++j) CHECK_NEAR(1.4, b.fastest(from, j), 0.01);
  CHECK(b.fastest(from, 4) <= 0.101);
  b.run(4.0);
  const std::vector<double> limit{2.8274, -1.7907, 1.3823, -1.7907, 0.019};
  for (std::size_t j = 0; j < 5; ++j) CHECK_NEAR(limit[j], b.commands.back()[j], 1e-9);
}

// (c) 리더 값이 끊기면 그 자리에서 멈추고, 돌아오면 다시 천천히 맞추기부터
SRF_TEST(arm_holds_when_the_leader_goes_silent_and_realigns) {
  Bench b;
  b.run(0.3);
  CHECK(b.set("enable_arm", true).success);
  b.run(0.5);
  CHECK(b.arm_is("follow"));
  b.alive = false;
  b.run(0.25);
  CHECK(b.arm_is("hold"));
  const std::size_t silent = b.commands.size();
  const auto held = b.commands.back();
  b.run(2.0);
  CHECK_EQ(silent, b.commands.size());  // 명령을 내지 않는다 = 컨트롤러가 마지막 명령을 지킨다
  b.alive = true;
  b.joints = {0.8, 0.8, 0.0, 0.0, 0.010};  // 그새 리더가 딴 데로 갔다
  b.run(0.5);
  CHECK(b.arm_is("align"));
  CHECK_NEAR(0.3, b.fastest(silent - 1, 0), 0.01);
  CHECK(std::abs(b.commands[silent][0] - held[0]) < 0.004);
}

// (c) 관절 값은 오는데 토크 상태가 끊긴다 = 리더의 OpenCR 이 빠졌다 (엔진은 옛 관절 값을 계속 낸다)
SRF_TEST(stale_leader_board_stops_arm_and_base) {
  Bench b;
  b.drive(0.1, 0.0);
  b.run(0.3);
  CHECK(b.set("enable_arm", true).success);
  CHECK(b.set("enable_base", true).success);
  b.run(1.0);
  CHECK(b.arm_is("follow"));
  CHECK_NEAR(0.1, b.twists.back().linear.x, 1e-6);
  b.arm_torque = b.wheel_torque = "unknown";
  b.step(), b.step();
  CHECK(b.arm_is("hold"));
  CHECK(b.base_is("off"));
  CHECK_EQ(0.0, b.twists.back().linear.x);
}

// (d) 처음에는 둘 다 꺼짐. 팔과 바퀴는 따로다
SRF_TEST(starts_off_and_arm_and_base_are_separate) {
  Bench b;
  b.joints[0] = 0.5;
  b.drive(0.1, 0.2);
  b.run(1.0);
  CHECK(b.arm_is("off"));
  CHECK(b.base_is("off"));
  CHECK(b.commands.empty());
  CHECK(b.twists.empty());
  CHECK(b.set("enable_arm", true).success);
  b.run(0.5);
  CHECK(!b.commands.empty());
  CHECK(b.twists.empty());  // 팔만
  CHECK(b.set("enable_arm", false).success);
  const std::size_t arm = b.commands.size();
  CHECK(b.set("enable_base", true).success);
  b.run(0.5);
  CHECK_EQ(arm, b.commands.size());  // 바퀴만
  CHECK(!b.twists.empty());
}

// (e) 리더 토크가 켜져 있거나 모르면 거절하고 까닭을 말한다
SRF_TEST(refuses_when_the_leader_torque_is_on_or_unknown) {
  for (const std::string torque : {"on", "unknown"}) {
    Bench b;
    b.arm_torque = b.wheel_torque = torque;
    b.run(0.5);
    for (const char* service : {"enable_arm", "enable_base"}) {
      const auto r = b.set(service, true);
      CHECK(!r.success);
      CHECK(r.message.find("토크") != std::string::npos);
    }
    b.run(0.5);
    CHECK(b.commands.empty());
    CHECK(b.twists.empty());
  }
  Bench silent;
  silent.alive = false;
  silent.run(0.5);
  CHECK(!silent.set("enable_arm", true).success);
  CHECK(!silent.set("enable_base", true).success);
  // 바퀴 토크만 켜져 있으면 팔은 된다 (팔만 쓰는 때)
  Bench arm_only;
  arm_only.wheel_torque = "on";
  arm_only.run(0.5);
  CHECK(arm_only.set("enable_arm", true).success);
  CHECK(!arm_only.set("enable_base", true).success);
}

// 따라가는 중에 리더 토크가 켜지면 팔은 멈추고, 팔로워 팔의 토크가 꺼지면 따라가기도 꺼진다 (토크를 켤 때 쌓인 명령으로 튀지 않게)
SRF_TEST(torque_changes_while_following) {
  Bench b;
  b.run(0.3);
  CHECK(b.set("enable_arm", true).success);
  b.run(0.5);
  b.arm_torque = "on";
  b.step(), b.step();
  CHECK(b.arm_is("hold"));
  b.arm_torque = "off";
  b.run(0.5);
  CHECK(b.arm_is("follow"));
  b.own_torque = "off";
  b.step(), b.step();
  CHECK(b.arm_is("off"));
  b.own_torque = "on";
  b.run(0.5);
  CHECK(b.arm_is("off"));
}

SRF_TEST(gripper_closes_past_zero_and_keeps_its_command) {
  Bench b;
  b.joints[4] = 0.0;  // OpenCR 은 다 닫힌 그리퍼를 0 으로 읽는다
  b.run(0.3);
  CHECK(b.set("enable_arm", true).success);
  b.run(3.0);
  CHECK_NEAR(-0.010, b.commands.back()[4], 1e-9);
  CHECK(b.arm_is("follow"));
  // 물건을 쥐어 덜 닫힌 채로 재여도, 껐다 켤 때 잰 값에서 시작하지 않는다 (놓친다)
  b.stuck = true;
  b.measured[4] = 0.004;
  CHECK(b.set("enable_arm", false).success);
  b.run(0.2);
  CHECK(b.set("enable_arm", true).success);
  b.step(), b.step();
  CHECK_NEAR(-0.010, b.commands.back()[4], 1e-9);
}

SRF_TEST(base_limits_deadband_and_acceleration) {
  Bench b;
  b.run(0.3);
  CHECK(b.set("enable_base", true).success);
  b.drive(0.004, 0.02);  // 멈춘 바퀴의 잡음만큼
  b.run(0.5);
  CHECK_EQ(0.0, b.twists.back().linear.x);
  CHECK_EQ(0.0, b.twists.back().angular.z);
  b.drive(0.15, 0.4);
  const std::size_t from = b.twists.size();
  b.run(1.0);
  CHECK_NEAR(0.15, b.twists.back().linear.x, 1e-9);
  CHECK_NEAR(0.4, b.twists.back().angular.z, 1e-9);
  double fastest = 0.0;
  for (std::size_t i = from; i < b.twists.size(); ++i) fastest = std::max(fastest, (b.twists[i].linear.x - b.twists[i - 1].linear.x) / 0.01);
  CHECK_NEAR(1.0, fastest, 0.01);
  b.drive(3.0, -9.0);
  b.run(2.0);
  CHECK_NEAR(0.22, b.twists.back().linear.x, 1e-9);
  CHECK_NEAR(-1.0, b.twists.back().angular.z, 1e-9);
}

// 바퀴: 끊기면 가속 한계 없이 바로 0, 돌아와도 저절로 가지 않는다
SRF_TEST(base_stops_at_once_and_needs_enabling_again) {
  Bench b;
  b.drive(0.2, 0.0);
  b.run(0.3);
  CHECK(b.set("enable_base", true).success);
  b.run(1.0);
  CHECK_NEAR(0.2, b.twists.back().linear.x, 1e-9);
  b.alive = false;
  b.run(0.22);
  CHECK_EQ(0.0, b.twists.back().linear.x);
  CHECK_NEAR(0.2, b.twists[b.twists.size() - 2].linear.x, 1e-9);  // 바로 앞까지 0.2 — 서서히 줄이지 않았다
  CHECK(b.base_is("off"));
  const std::size_t stopped = b.twists.size();
  b.alive = true;
  b.run(1.0);
  CHECK_EQ(stopped, b.twists.size());
  CHECK(b.set("enable_base", true).success);
  b.run(1.0);
  CHECK_NEAR(0.2, b.twists.back().linear.x, 1e-9);
  CHECK(b.set("enable_base", false).success);
  CHECK_EQ(0.0, b.twists.back().linear.x);
}

// 덜 온 리더 값 (nan · 빠진 관절) 은 안 온 것으로 친다
SRF_TEST(broken_leader_values_count_as_silence) {
  Bench b;
  b.drive(0.1, 0.0);
  b.run(0.3);
  CHECK(b.set("enable_arm", true).success);
  CHECK(b.set("enable_base", true).success);
  b.run(0.5);
  b.joints[2] = std::nan("");
  b.run(0.3);
  CHECK(b.arm_is("hold"));
  CHECK(b.base_is("off"));
  for (const auto& command : b.commands)
    for (const double value : command) CHECK(std::isfinite(value));
}

// 실기처럼 TCP 로 이은 리더: 리더의 cmd_vel · tf 가 팔로워에 섞이지 않고, 팔로워의 명령이 리더로 가지 않는다. 리더 App 이 죽으면 선다
SRF_TEST(leader_link_over_tcp_does_not_mix_topics) {
  srf_engine::Context::Options options;
  options.name = "leader";
  options.network.host = "127.0.0.1";  // 포트 0 = 빈 포트
  options.network.announce = false;
  auto leader = std::make_unique<srf_engine::Context>(options);
  srf_engine::Context follower;
  const auto link = physical_ai::make_leader_link(srf_engine::net::PeerServer("127.0.0.1:" + std::to_string(leader->peer_network()->port())), nullptr);
  std::atomic<int> mixed{0}, echoed{0};
  std::string state;
  std::mutex mutex;
  follower.topics().subscribe<Twist>("cmd_vel", [&](const Twist&) { ++mixed; });
  follower.topics().subscribe<TFMessage>("tf", [&](const TFMessage&) { ++mixed; });
  leader->topics().subscribe<JointState>("arm_joint_command", [&](const JointState&) { ++echoed; });
  leader->topics().subscribe<JointState>("leader/joint_states", [&](const JointState&) { ++echoed; });
  std::atomic<int> commands{0};
  follower.topics().subscribe<JointState>("arm_joint_command", [&](const JointState&) { ++commands; });
  follower.topics().subscribe<String>("leader_follower/state", [&](const String& m) {
    std::lock_guard<std::mutex> lock(mutex);
    state = m.data;
  }, srf_engine::QOS_LATCHED);
  auto node = std::make_unique<physical_ai::LeaderFollowerNode>(follower, *link);
  const auto wait = [&](double seconds, const std::function<bool()>& done) {
    for (int i = 0; i < static_cast<int>(seconds * 100) && !done(); ++i) {
      if (leader) {
        JointState m;
        m.name = kArm, m.position = {0.0, 0.0, 0.0, 0.0, 0.010}, m.velocity.assign(5, 0.0);
        m.name.insert(m.name.end(), {"wheel_left_joint", "wheel_right_joint"}), m.position.insert(m.position.end(), {0.0, 0.0}), m.velocity.insert(m.velocity.end(), {3.0, 3.0});
        leader->topics().publish("joint_states", m);
        leader->topics().publish("arm/torque_state", String{"off"}, physical_ai::QOS_TORQUE_STATE);
        leader->topics().publish("wheel/torque_state", String{"off"}, physical_ai::QOS_TORQUE_STATE);
        leader->topics().publish("cmd_vel", Twist{}, srf_engine::QOS_CMD_VEL);
        leader->topics().publish("tf", TFMessage{}, srf_engine::QOS_TF);
      }
      JointState own;
      own.name = kArm, own.position = {0.0, 0.0, 0.0, 0.0, 0.010};
      follower.topics().publish("joint_states", own);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return done();
  };
  const auto set = [&](const char* service) { return follower.services().call<SetBoolRequest, SetBoolResponse>(std::string("leader_follower/") + service, {true}).success; };
  const auto has = [&](const char* text) {
    std::lock_guard<std::mutex> lock(mutex);
    return state.find(text) != std::string::npos;
  };
  CHECK(wait(8.0, [&] { return set("enable_arm"); }));
  CHECK(set("enable_base"));
  CHECK(wait(3.0, [&] { return commands.load() > 20 && has("\"arm\":\"follow\""); }));
  CHECK_EQ(0, mixed.load());
  CHECK_EQ(0, echoed.load());
  leader->shutdown(), leader.reset();
  CHECK(wait(2.0, [&] { return has("\"arm\":\"hold\"") && has("\"base\":\"off\""); }));
  link->shutdown();
  node.reset();
}
