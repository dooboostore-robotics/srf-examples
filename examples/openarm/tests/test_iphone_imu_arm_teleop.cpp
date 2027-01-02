// 폰으로 팔 움직이기 (engine/nodes/iphone_imu_arm_teleop_node.hpp): 켜기 전에는 아무것도 안 보내고, 처음 걸음은 있는 자리이고, 폰이 끊기거나 팔이 막히면 서서 기다렸다가 이어 가고, 누가 팔을 세우면 꺼진 채로 있다. ./run-tests.sh
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "engine/nodes/iphone_imu_arm_teleop_node.hpp"
#include "openarm_srf/arms/arm_check.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_engine/urdf.hpp"
#include "test_framework.hpp"

namespace {

using namespace std::chrono_literals;
namespace control = srf_engine::msgs::control;
namespace math = srf_engine::math;
using srf_engine::msgs::Quaternion;
using State = srf_engine::msgs::lifecycle_msgs::State;

const std::string kController = "left_joint_trajectory_controller";

struct Config {
  srf_engine::AppConfig app = srf_engine::AppConfig::load(std::getenv("OPENARM_CONFIG"));
  openarm_srf::ArmsConfig arms = openarm_srf::ArmsConfig::load(app);
  openarm_srf::ArmCheck check{arms};
  std::vector<openarm_srf::Joint> joints = arms.joints();
};

Quaternion about(double x, double y, double z, double angle) { return math::from_axis_angle({x, y, z}, angle); }

double apart(const Quaternion& a, const Quaternion& b) { return 2.0 * std::acos(std::min(1.0, std::abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w))); }

// 폰 하나 (설정에는 둘: 하나만 붙어도 된다) · 가짜 팔 하나 · 노드. 팔은 받은 목표에 바로 가 있다
struct Bench {
  Config config;
  srf_engine::Context context;
  std::mutex mutex;
  std::vector<double> at = {0.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0};
  std::vector<control::FollowJointTrajectoryGoal> goals;
  Quaternion held = math::from_yaw(1.0);  // 폰의 동서남북은 제멋대로다
  bool phone_on = true;
  bool picky = false;    // 팔이 길을 모두 거절한다: 노드와 팔은 몇 ms 다른 자리로 본다
  bool stopped = false;  // E-STOP
  double late = 0.0;  // s: 이만큼 밀려 온다
  double pushed_at = -1e9, push = 0.0, drop = 0.0;  // s, m, m: 이때부터 0.8 초 동안 폰의 위쪽으로 밀며 내린다
  std::vector<std::string> joints;
  std::unique_ptr<srf_engine::ActionServer<control::FollowJointTrajectoryGoal, control::FollowJointTrajectoryFeedback, control::FollowJointTrajectoryResult>> arm;
  decltype(arm) other;  // 오른팔: 서 있기만 한다
  std::unique_ptr<openarm::IphoneImuArmTeleopNode> node;
  std::atomic<bool> done{false};
  std::thread world;

  Bench() {
    joints = config.arms.controller(kController).joints;
    using Server = std::decay_t<decltype(*arm)>;
    arm = std::make_unique<Server>(context, kController + "/follow_joint_trajectory", [this](auto& goal) {
      std::string refusal;  // 진짜 제어기처럼 닿을 길은 거절한다
      bool standing = false;
      {
        std::lock_guard<std::mutex> lock(mutex);
        srf_manipulation::Pose now;
        for (const auto& joint : config.joints) now[joint.name] = 0.0;
        for (std::size_t i = 0; i < joints.size(); ++i) now[joints[i]] = at[i];
        refusal = config.check.path(joints, {goal.goal().trajectory.points.back().positions}, now);
        if (picky) refusal = "collision: a and b come within 28 mm";
        if (stopped) refusal = "the E-STOP is on", standing = true;
        goals.push_back(goal.goal());
        if (refusal.empty()) at = goal.goal().trajectory.points.back().positions;
      }
      control::FollowJointTrajectoryResult result;
      if (!refusal.empty()) {
        result.error_code = standing ? control::FollowJointTrajectoryResult::INVALID_GOAL : control::FollowJointTrajectoryResult::INVALID_TRAJECTORY, result.error_string = refusal, goal.abort();
        return result;
      }
      while (!goal.is_cancel_requested() && arm->pending() == 0) std::this_thread::sleep_for(2ms);
      if (!goal.is_cancel_requested()) result.error_code = control::FollowJointTrajectoryResult::INVALID_GOAL, goal.request_cancel();  // 새 목표가 대신했다: ArmControllerNode 와 같다
      return result;
    }, [](const control::FollowJointTrajectoryGoal&) { return true; });
    other = std::make_unique<Server>(context, "right_joint_trajectory_controller/follow_joint_trajectory", [this](auto& goal) {
      while (!goal.is_cancel_requested() && other->pending() == 0) std::this_thread::sleep_for(2ms);
      control::FollowJointTrajectoryResult result;
      if (!goal.is_cancel_requested()) result.error_code = control::FollowJointTrajectoryResult::INVALID_GOAL, goal.request_cancel();
      return result;
    }, [](const control::FollowJointTrajectoryGoal&) { return true; });
    world = std::thread([this] {
      while (!done) {
        srf_engine::msgs::JointState state;
        srf_engine::msgs::Imu imu;
        bool on = false;
        {
          std::lock_guard<std::mutex> lock(mutex);
          state.name = joints, state.position = at;
          for (const auto& joint : config.joints)
            if (std::find(joints.begin(), joints.end(), joint.name) == joints.end()) state.name.push_back(joint.name), state.position.push_back(0.0);  // 다른 팔 · 그리퍼는 서 있다
          const double part = (context.now() - pushed_at) / 0.8;  // 부드럽게 떠나고 멈춘다 (최소 저크)
          const double pull = part > 0.0 && part < 1.0 ? (60.0 * part - 180.0 * part * part + 120.0 * part * part * part) / 0.64 : 0.0;
          const auto up = math::rotate(math::conjugate(held), {0.0, 0.0, 9.80665 - drop * pull});
          imu.linear_acceleration = {up.x + 0.1, up.y + push * pull - 0.1, up.z};  // 진짜 폰처럼 조금 치우쳤다
          imu.orientation = held, imu.header.stamp = context.now() - late, on = phone_on;
        }
        context.topics().publish("joint_states", state);
        if (on) context.topics().publish("iphone_left/imu/data", imu);
        std::this_thread::sleep_for(10ms);
      }
    });
    const auto teleop = srf_engine::Json::parse(R"({"input_timeout": 0.3, "calibration_delay": 0.0, "max_speed": 0.8, "push": 1.0, "arms": {"iphone_left": {"controller": "left_joint_trajectory_controller"}, "iphone_right": {"controller": "right_joint_trajectory_controller"}}})").value();
    node = std::make_unique<openarm::IphoneImuArmTeleopNode>(context, teleop, config.arms, config.check);
    std::this_thread::sleep_for(200ms);
  }
  ~Bench() {
    done = true;
    world.join();
    node.reset();
    arm.reset();
    other.reset();
  }

  std::size_t sent() {
    std::lock_guard<std::mutex> lock(mutex);
    return goals.size();
  }
  void hold(const Quaternion& q) {
    std::lock_guard<std::mutex> lock(mutex);
    held = q;
  }
  // 사람의 빠르기로 돌린다: 한 번에 돌리면 튄 것이다
  void turn(const std::function<Quaternion(double)>& way) {
    for (int i = 1; i <= 50; ++i, std::this_thread::sleep_for(20ms)) hold(way(i / 50.0));
    std::this_thread::sleep_for(500ms);
  }
  // 가만히 → 앞을 위로 → 내려서 가만히. ahead: rad, 폰의 세상에서 사람의 앞
  void calibrate(double ahead) {
    const auto start = held;
    const auto raised = [&](double angle) { return math::multiply(about(std::sin(ahead), -std::cos(ahead), 0.0, angle), start); };
    std::this_thread::sleep_for(600ms);
    for (int i = 1; i <= 25; ++i, std::this_thread::sleep_for(20ms)) hold(raised(0.6 * i / 25.0));
    for (int i = 24; i >= 0; --i, std::this_thread::sleep_for(20ms)) hold(raised(0.6 * i / 25.0));
    std::this_thread::sleep_for(600ms);
  }
  // 켜고, 폰의 위쪽을 앞으로 가르친다
  bool follow() {
    if (!node->activate()) return false;
    const auto top = math::rotate(held, {0.0, 1.0, 0.0});
    calibrate(std::atan2(top.y, top.x));
    return true;
  }
  srf_engine::msgs::Transform gripper() {
    std::string error;
    const auto chain = srf_manipulation::ArmChain::from_urdf(srf_engine::parse_urdf(config.arms.urdf()), config.arms.root_frame(), config.arms.controller(kController).tip, joints, error);
    std::lock_guard<std::mutex> lock(mutex);
    return chain.value().fk({at.begin(), at.end()});
  }
  bool active() const { return node->get_current_state().id == State::PRIMARY_STATE_ACTIVE; }
  void phone(bool on) {
    std::lock_guard<std::mutex> lock(mutex);
    phone_on = on;
  }
  bool ends() {
    for (int i = 0; i < 400 && active(); ++i) std::this_thread::sleep_for(10ms);
    return !active();
  }
};

}  // namespace

SRF_TEST(iphone_teleop_moves_nothing_until_a_person_activates_it_and_begins_where_the_arm_is) {
  Bench bench;
  CHECK(!bench.active());
  CHECK_EQ(std::size_t{0}, bench.sent());
  CHECK(bench.node->activate());
  std::this_thread::sleep_for(300ms);
  CHECK(bench.sent() > 0);
  std::lock_guard<std::mutex> lock(bench.mutex);
  const std::vector<double> begin = {0.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0};
  for (std::size_t i = 0; i < begin.size(); ++i) CHECK_NEAR(begin[i], bench.goals.front().trajectory.points.back().positions[i], 1e-3);
}

SRF_TEST(iphone_teleop_moves_the_hand_with_the_phone_and_brings_it_back) {
  // 로봇의 축으로 (x 앞, y 왼쪽, z 위): 앞을 들기 · 내리기 · 왼쪽 · 오른쪽 · 섞어서. 손은 0.5 m 뒤의 팔꿈치를 중심으로 돈다
  struct Case { double elbow; Quaternion turned; };
  for (const auto& [elbow, turned] : {Case{1.5, about(0, 1, 0, -0.4)}, {1.5, about(0, 1, 0, 0.3)}, {1.5, about(0, 0, 1, 0.3)}, {1.5, about(0, 0, 1, -0.2)}, {1.5, about(0.6, 0.0, 0.8, -0.3)}, {0.0, about(0, 1, 0, -0.5)}}) {
    Bench bench;
    {
      std::lock_guard<std::mutex> lock(bench.mutex);
      bench.at[3] = elbow;
    }
    std::this_thread::sleep_for(50ms);
    const auto start = bench.held;
    const auto top = math::rotate(start, {0.0, 1.0, 0.0});
    const auto ahead = math::from_yaw(std::atan2(top.y, top.x));
    const auto phone = [&](double part) { return math::multiply(math::multiply(math::multiply(ahead, math::slerp({0, 0, 0, 1}, turned, part)), math::conjugate(ahead)), start); };
    const auto before = bench.gripper();
    CHECK(bench.follow());
    std::this_thread::sleep_for(100ms);  // 첫 걸음이 폰의 기준을 잡는다
    bench.turn(phone);
    std::this_thread::sleep_for(3s);
    const auto after = bench.gripper();
    const auto arm = math::rotate(turned, {0.5, 0.0, 0.0});
    const double x = after.translation.x - before.translation.x, y = after.translation.y - before.translation.y, z = after.translation.z - before.translation.z;
    std::printf("  elbow %.1f: wanted (%.3f %.3f %.3f), went (%.3f %.3f %.3f), turned %.2f off\n", elbow, arm.x - 0.5, arm.y, arm.z, x, y, z, apart(math::multiply(turned, before.rotation), after.rotation));
    CHECK_NEAR(0.0, std::hypot(x - (arm.x - 0.5), y - arm.y, z - arm.z), 0.03);
    std::this_thread::sleep_for(1s);  // 가만히 있는 동안 목표가 손끝에 붙어도 달라지지 않는다
    bench.turn([&](double part) { return phone(1.0 - part); });
    std::this_thread::sleep_for(3s);
    const auto back = bench.gripper();
    std::printf("  elbow %.1f: back within %.3f\n", elbow, std::hypot(back.translation.x - before.translation.x, back.translation.y - before.translation.y, back.translation.z - before.translation.z));
    CHECK_NEAR(0.0, std::hypot(back.translation.x - before.translation.x, back.translation.y - before.translation.y, back.translation.z - before.translation.z), elbow > 0.0 ? 0.01 : 0.04);  // 차렷에서는 손이 몸 가까이라 틈을 두고 선다
    CHECK(bench.active());
    std::lock_guard<std::mutex> lock(bench.mutex);
    for (const auto& goal : bench.goals) CHECK(goal.trajectory.points.back().time_from_start >= 0.15 - 1e-9);
  }
}

SRF_TEST(iphone_teleop_learns_ahead_from_the_raise_whatever_the_grip) {
  const double ahead = -0.7;  // 사람의 앞: 폰의 위쪽과 상관없다
  for (const auto& grip : {math::from_yaw(2.0), about(1.0, 0.0, 0.0, 1.4), math::multiply(math::from_yaw(-2.5), about(0.0, 1.0, 0.0, 3.0))}) {
    Bench bench;
    bench.hold(grip);
    const auto before = bench.gripper().translation;
    CHECK(bench.node->activate());
    std::this_thread::sleep_for(600ms);
    bench.turn([&](double part) { return math::multiply(math::from_yaw(0.6 * part), grip); });  // 옆으로 돌린 것은 배우지 않는다
    bench.turn([&](double part) { return math::multiply(math::from_yaw(0.6 - 0.6 * part), grip); });
    bench.calibrate(ahead);
    const auto begin = bench.gripper().translation;
    CHECK_NEAR(0.0, std::hypot(begin.x - before.x, begin.y - before.y, begin.z - before.z), 0.002);  // 배우는 동안 팔은 서 있다
    bench.turn([&](double part) { return math::multiply(about(std::sin(ahead), -std::cos(ahead), 0.0, 0.4 * part), grip); });
    std::this_thread::sleep_for(1s);
    const auto up = bench.gripper().translation;
    std::printf("  elbow grip: raised, went (%.3f %.3f %.3f)\n", up.x - begin.x, up.y - begin.y, up.z - begin.z);
    CHECK_NEAR(0.0, std::hypot(up.x - begin.x - 0.5 * (std::cos(0.4) - 1.0), up.y - begin.y, up.z - begin.z - 0.5 * std::sin(0.4)), 0.02);
  }
}

SRF_TEST(iphone_teleop_goes_as_far_as_it_can_and_leaves_at_once_when_the_phone_turns_back) {
  for (const double angle : {2.0, -2.0}) {  // 왼쪽으로 · 오른쪽으로: 몸에 막히거나 팔이 못 닿는다
    Bench bench;
    const auto start = bench.held;
    CHECK(bench.follow());
    std::this_thread::sleep_for(100ms);
    const auto phone = [&](double at) { return math::multiply(math::from_yaw(at), start); };
    bench.turn([&](double part) { return phone(part * angle); });
    std::this_thread::sleep_for(5s);
    CHECK(bench.active());
    const auto stands = bench.gripper().translation;
    std::this_thread::sleep_for(500ms);
    const auto still = bench.gripper().translation;
    CHECK_NEAR(0.0, std::hypot(still.x - stands.x, still.y - stands.y, still.z - stands.z), 0.005);
    bench.turn([&](double part) { return phone(angle - part * std::copysign(0.4, angle)); });
    std::this_thread::sleep_for(1s);
    const auto left = bench.gripper().translation;
    std::printf("  elbow way %.1f: stood at (%.3f %.3f %.3f), left by %.3f\n", angle, stands.x, stands.y, stands.z, std::hypot(left.x - stands.x, left.y - stands.y, left.z - stands.z));
    CHECK(std::hypot(left.x - stands.x, left.y - stands.y, left.z - stands.z) > 0.08);
    CHECK(bench.active());
  }
}

SRF_TEST(iphone_teleop_waits_for_a_lost_phone_and_goes_on_from_where_the_arm_stands) {
  for (const double meanwhile : {0.4, 2.5}) {  // rad: 끊긴 동안 폰을 돌렸다. 2.5 는 폰이 방향을 새로 잡은 것과 같다
    Bench bench;
    const auto begin = bench.gripper().rotation;
    CHECK(bench.follow());
    std::this_thread::sleep_for(200ms);
    bench.phone(false);
    std::this_thread::sleep_for(600ms);
    CHECK(bench.active());
    const auto held = math::multiply(math::from_yaw(meanwhile), bench.held);
    bench.hold(held);
    bench.phone(true);
    std::this_thread::sleep_for(700ms);
    CHECK(bench.active());
    CHECK_NEAR(0.0, apart(begin, bench.gripper().rotation), 0.01);
    bench.turn([&](double part) { return math::multiply(math::from_yaw(0.3 * part), held); });
    CHECK_NEAR(0.3, apart(begin, bench.gripper().rotation), 0.02);
  }
}

SRF_TEST(iphone_teleop_a_stopped_arm_does_not_start_when_its_phone_comes_back) {
  Bench bench;
  CHECK(bench.follow());
  bench.phone(false);
  std::this_thread::sleep_for(600ms);
  CHECK(bench.active());
  srf_engine::ActionClient<control::FollowJointTrajectoryGoal, control::FollowJointTrajectoryFeedback, control::FollowJointTrajectoryResult> page(bench.context, kController + "/follow_joint_trajectory");
  CHECK(page.cancel_all_goals());
  CHECK(bench.ends());
  bench.phone(true);
  std::this_thread::sleep_for(100ms);
  const auto sent = bench.sent();
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(sent, bench.sent());
}

SRF_TEST(iphone_teleop_takes_a_phone_that_comes_later) {
  Bench bench;
  const auto begin = bench.gripper().rotation;
  bench.phone(false);
  std::this_thread::sleep_for(400ms);
  CHECK(bench.node->activate());
  const auto held = math::from_yaw(-2.0);  // 켤 때와 다르게 들고 온다
  bench.hold(held);
  std::this_thread::sleep_for(300ms);
  bench.phone(true);
  std::this_thread::sleep_for(300ms);
  bench.calibrate(0.0);
  CHECK(bench.active());
  CHECK_NEAR(0.0, apart(begin, bench.gripper().rotation), 0.01);
  bench.turn([&](double part) { return math::multiply(math::from_yaw(0.3 * part), held); });
  CHECK_NEAR(0.3, apart(begin, bench.gripper().rotation), 0.02);
}

SRF_TEST(iphone_teleop_stands_while_the_arm_refuses_the_way_and_goes_on) {
  Bench bench;
  const auto start = bench.held;
  const auto begin = bench.gripper().rotation;
  CHECK(bench.follow());
  std::this_thread::sleep_for(200ms);
  const auto refuse = [&](bool on) {
    std::lock_guard<std::mutex> lock(bench.mutex);
    bench.picky = on;
  };
  refuse(true);
  bench.turn([&](double part) { return math::multiply(math::from_yaw(0.3 * part), start); });
  CHECK(bench.active());
  CHECK_NEAR(0.0, apart(begin, bench.gripper().rotation), 0.01);
  refuse(false);
  std::this_thread::sleep_for(1s);
  CHECK(bench.active());
  CHECK_NEAR(0.0, apart(begin, bench.gripper().rotation), 0.02);  // 못 간 만큼은 잊었다: 목표가 손끝에 와 있다
  bench.turn([&](double part) { return math::multiply(math::from_yaw(0.3 + 0.3 * part), start); });
  CHECK_NEAR(0.3, apart(begin, bench.gripper().rotation), 0.02);
}

SRF_TEST(iphone_teleop_goes_on_after_more_than_150_degrees) {
  Bench bench;
  const auto start = bench.held;
  CHECK(bench.follow());
  bench.turn([&](double part) { return math::multiply(math::from_yaw(3.0 * part), start); });
  bench.turn([&](double part) { return math::multiply(math::from_yaw(3.0 + 3.0 * part), start); });
  CHECK(bench.active());
}

SRF_TEST(iphone_teleop_the_e_stop_ends_it_also_while_it_waits_for_the_phones) {
  Bench bench;
  bench.phone(false);
  std::this_thread::sleep_for(400ms);
  CHECK(bench.node->activate());
  const auto stop = [&](bool on) {
    std::lock_guard<std::mutex> lock(bench.mutex);
    bench.stopped = on;
  };
  stop(true);
  CHECK(bench.ends());
  CHECK(bench.node->state_reason().find("E-STOP") != std::string::npos);
  stop(false), bench.phone(true);
  std::this_thread::sleep_for(200ms);
  const auto sent = bench.sent();
  std::this_thread::sleep_for(300ms);
  CHECK(!bench.active());
  CHECK_EQ(sent, bench.sent());
}

SRF_TEST(iphone_teleop_turns_by_the_sensitivity) {
  Bench bench;
  const auto start = bench.held;
  const auto begin = bench.gripper().rotation;
  const auto set = [&](double value) {
    try {
      bench.node->set_parameter("sensitivity", value);
      return true;
    } catch (const std::exception&) {
      return false;
    }
  };
  CHECK(!set(0.0));
  CHECK(set(0.5));
  CHECK(bench.follow());
  const auto yaw = [&](double angle) { return math::multiply(math::from_yaw(angle), start); };
  bench.turn([&](double part) { return yaw(0.4 * part); });
  CHECK_NEAR(0.2, apart(begin, bench.gripper().rotation), 0.02);
  CHECK(set(1.0));
  std::this_thread::sleep_for(300ms);
  std::this_thread::sleep_for(1s);
  CHECK_NEAR(0.4, apart(begin, bench.gripper().rotation), 0.03);  // 움직이는 중에 바꾸면 부드럽게 새 자리로
  bench.turn([&](double part) { return yaw(0.4 - 0.4 * part); });
  std::this_thread::sleep_for(1s);
  CHECK_NEAR(0.0, apart(begin, bench.gripper().rotation), 0.02);
  CHECK(bench.active());
}

SRF_TEST(iphone_teleop_stands_when_the_orientation_jumps_or_was_missing) {
  for (const bool missing : {false, true}) {
    Bench bench;
    const auto begin = bench.gripper().rotation;
    CHECK(bench.follow());
    std::this_thread::sleep_for(200ms);
    if (missing) bench.hold({0.0, 0.0, 0.0, 0.0}), std::this_thread::sleep_for(100ms);
    bench.hold(math::from_yaw(2.5));
    std::this_thread::sleep_for(700ms);
    CHECK(bench.active());
    CHECK_NEAR(0.0, apart(begin, bench.gripper().rotation), 0.01);
  }
}

SRF_TEST(iphone_teleop_does_not_follow_motion_that_comes_late) {
  Bench bench;
  const auto start = bench.held;
  const auto begin = bench.gripper().rotation;
  CHECK(bench.follow());
  std::this_thread::sleep_for(200ms);
  {
    std::lock_guard<std::mutex> lock(bench.mutex);
    bench.late = 0.5;  // 계속 오지만 옛것이다
  }
  std::this_thread::sleep_for(100ms);
  bench.turn([&](double part) { return math::multiply(math::from_yaw(0.3 * part), start); });
  CHECK(bench.active());
  CHECK_NEAR(0.0, apart(begin, bench.gripper().rotation), 0.01);
}

SRF_TEST(iphone_teleop_lets_go_when_somebody_stops_the_arm) {
  Bench bench;
  CHECK(bench.follow());
  std::this_thread::sleep_for(300ms);
  srf_engine::ActionClient<control::FollowJointTrajectoryGoal, control::FollowJointTrajectoryFeedback, control::FollowJointTrajectoryResult> page(bench.context, kController + "/follow_joint_trajectory");
  CHECK(page.cancel_all_goals());  // 화면의 팔 멈추기
  CHECK(bench.ends());
  std::this_thread::sleep_for(100ms);
  const auto sent = bench.sent();
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(sent, bench.sent());
}

SRF_TEST(iphone_teleop_goes_ahead_and_back_when_the_phone_is_pushed) {
  Bench bench;
  const auto before = bench.gripper().translation;
  CHECK(bench.follow());
  std::this_thread::sleep_for(500ms);
  double was = before.x;
  for (const double way : {0.15, -0.1}) {
    {
      std::lock_guard<std::mutex> lock(bench.mutex);
      bench.push = way, bench.pushed_at = bench.context.now();
    }
    std::this_thread::sleep_for(3s);
    const auto now = bench.gripper().translation;
    std::printf("  pushed %.2f m, went %.3f\n", way, now.x - was);
    CHECK_NEAR(way, now.x - was, 0.02);
    CHECK_NEAR(0.0, std::hypot(now.y - before.y, now.z - before.z), 0.02);
    was = now.x;
  }
  {  // 책상에 내려놓는 폰
    std::lock_guard<std::mutex> lock(bench.mutex);
    bench.push = 0.15, bench.drop = 0.15, bench.pushed_at = bench.context.now();
  }
  std::this_thread::sleep_for(3s);
  CHECK_NEAR(was, bench.gripper().translation.x, 0.005);
  CHECK(bench.active());
}
