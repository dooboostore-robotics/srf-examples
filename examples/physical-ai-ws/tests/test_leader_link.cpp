// 리더 링크 (leader_link): 실기처럼 TCP 로 이은 두 App 의 토픽이 섞이지 않는지. LeaderFollowerNode 의 안전 규칙은 srf-teleop 의 tests/test_leader_follower.cpp
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "engine/robot_config.hpp"
#include "srf_teleop/nodes/leader_follower_node.hpp"
#include "test_framework.hpp"

namespace {
using namespace srf_engine::msgs;

const std::vector<std::string> kArm{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
}  // namespace

// 실기처럼 TCP 로 이은 리더: 리더의 cmd_vel · tf 가 팔로워에 섞이지 않고, 팔로워의 명령이 리더로 가지 않는다. 리더 App 이 죽으면 선다
SRF_TEST(leader_link_over_tcp_does_not_mix_topics) {
  srf_engine::Context::Options options;
  options.name = "leader";
  options.network.security = false;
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
  auto node = std::make_unique<srf_teleop::LeaderFollowerNode>(follower, *link);
  const auto wait = [&](double seconds, const std::function<bool()>& done) {
    for (int i = 0; i < static_cast<int>(seconds * 100) && !done(); ++i) {
      if (leader) {
        JointState m;
        m.name = kArm, m.position = {0.0, 0.0, 0.0, 0.0, 0.010}, m.velocity.assign(5, 0.0);
        m.name.insert(m.name.end(), {"wheel_left_joint", "wheel_right_joint"}), m.position.insert(m.position.end(), {0.0, 0.0}), m.velocity.insert(m.velocity.end(), {3.0, 3.0});
        leader->topics().publish("joint_states", m);
        leader->topics().publish("arm/torque_state", String{"off"}, srf_teleop::QOS_TORQUE_STATE);
        leader->topics().publish("wheel/torque_state", String{"off"}, srf_teleop::QOS_TORQUE_STATE);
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
