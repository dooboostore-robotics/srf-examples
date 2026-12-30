// 진짜 팔의 제어기 위에 지어낸 장치: 모터가 조용해졌다 돌아온 팔은 앞의 목표를 이어 가지 않는다. 가는 팔의 새 길은 갈아탈 자리에서부터 본다
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <thread>

#include "engine/robot.hpp"
#include "openarm_srf/arms/arm_goals.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/app_config.hpp"
#include "test_framework.hpp"

namespace {

using namespace std::chrono_literals;

struct Arms final : openarm_srf::OpenArmBaseHardware {  // 시킨 자리에 바로 가 있다
  explicit Arms(std::vector<openarm_srf::Joint> joints) : OpenArmBaseHardware(std::move(joints)), at(this->joints().size()) {}
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  bool is_connected() const override { return true; }
  std::vector<openarm_srf::JointState> state() const override {
    std::lock_guard<std::mutex> lock(mutex);
    std::vector<openarm_srf::JointState> out(at.size());
    for (std::size_t i = 0; i < at.size(); ++i) out[i].position = silent ? std::nan("") : at[i];
    return out;
  }
  void send(const std::vector<double>& target) override {
    std::lock_guard<std::mutex> lock(mutex);
    if (stuck) return;
    for (std::size_t i = 0; i < at.size(); ++i)
      if (std::isfinite(target[i])) at[i] = target[i];
  }
  void send_torque(bool) override {}
  void send_joint_torque(std::size_t, bool) override {}
  void quiet(bool on) {
    std::lock_guard<std::mutex> lock(mutex);
    silent = on;
  }
  mutable std::mutex mutex;
  std::vector<double> at;
  bool silent = false;
  bool stuck = false;  // 시킨 대로 가지 않는다
};

}  // namespace

SRF_TEST(arm_controller_ends_the_steps_when_a_motor_is_silent) {
  const auto config = srf_engine::AppConfig::load(std::getenv("OPENARM_CONFIG") != nullptr ? std::getenv("OPENARM_CONFIG") : "artifacts/tests.yaml");
  const auto arms = openarm_srf::ArmsConfig::load(config);
  const openarm_srf::ArmCheck check(arms);
  Arms device(arms.joints());
  srf_engine::Context::Options app;
  app.executor_threads = 2;
  srf_engine::Context context(app);
  openarm::Robot robot(context, device, arms, check, openarm::Robot::Start::Active);
  robot.start();
  const auto& names = arms.controller("left_joint_trajectory_controller").joints;
  openarm_srf::ArmGoals goals(context, "left_joint_trajectory_controller", names);
  std::vector<double> to(names.size(), 0.0);
  std::this_thread::sleep_for(300ms);
  to[3] = 0.05;
  CHECK_EQ(std::string(), goals.step(to, 0.2));
  std::this_thread::sleep_for(400ms);
  CHECK_EQ(std::string(), goals.trouble());
  device.quiet(true);
  std::this_thread::sleep_for(300ms);
  CHECK_EQ(std::string("a motor is silent"), goals.step(to, 0.2));  // 가던 것이 끝났다
  CHECK(!goals.step(to, 0.2).empty());  // 조용한 동안은 받지 않는다
  CHECK_EQ(std::string(), goals.refused());  // 이 길만 안 되는 것이 아니다: 다른 걸음을 보내 볼 일이 아니다
}

SRF_TEST(arm_controller_looks_at_a_new_path_from_where_it_leaves_the_one_before) {
  namespace control = srf_engine::msgs::control;
  const auto config = srf_engine::AppConfig::load(std::getenv("OPENARM_CONFIG") != nullptr ? std::getenv("OPENARM_CONFIG") : "artifacts/tests.yaml");
  const auto arms = openarm_srf::ArmsConfig::load(config);
  const openarm_srf::ArmCheck check(arms);
  Arms device(arms.joints());
  device.stuck = true;  // 잰 자리는 내내 0: 길 위의 자리와 멀어진다
  srf_engine::Context::Options app;
  app.executor_threads = 2;
  srf_engine::Context context(app);
  openarm::Robot robot(context, device, arms, check, openarm::Robot::Start::Active);
  robot.start();
  std::this_thread::sleep_for(300ms);
  const auto& names = arms.controller("left_joint_trajectory_controller").joints;
  srf_engine::ActionClient<control::FollowJointTrajectoryGoal, control::FollowJointTrajectoryFeedback, control::FollowJointTrajectoryResult> client(context, "left_joint_trajectory_controller/follow_joint_trajectory");
  const auto send = [&](std::vector<std::pair<double, double>> path) {  // (때, 팔꿈치)
    control::FollowJointTrajectoryGoal goal;
    goal.trajectory.joint_names = names;
    for (const auto& [time, elbow] : path) {
      auto& point = goal.trajectory.points.emplace_back();
      point.time_from_start = time;
      point.positions.assign(names.size(), 0.0);
      point.positions[3] = elbow;
    }
    return client.send_goal(goal);
  };
  const auto why = [](const auto& handle) {
    const auto outcome = handle->result(3.0);
    const auto* result = std::any_cast<control::FollowJointTrajectoryResult>(&outcome.result);
    return result != nullptr ? result->error_string : std::string("no result");
  };
  const auto before = send({{4.0, 0.4}});
  std::this_thread::sleep_for(2s);  // 길은 0.2 에 있다
  CHECK(why(send({{0.0, 0.0}, {1.0, 0.0}})).find("point at 0 s") != std::string::npos);  // 잰 자리에는 맞지만 거기서 떠나지 않는다
  CHECK(why(send({{0.01, 0.0}})).find("faster") != std::string::npos);
  CHECK(before->status() == srf_engine::GoalStatus::Accepted);  // 거절은 앞의 길을 건드리지 않는다
  const auto next = send({{0.0, 0.21}, {0.5, 0.21}});
  CHECK(next->result(3.0).status == srf_engine::GoalStatus::Succeeded);
  CHECK(before->result(1.0).status == srf_engine::GoalStatus::Canceled);
}
