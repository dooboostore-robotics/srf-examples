#pragma once
// 시험의 팔: 관절 하나짜리 제어기 "left" 가 목표까지 곧게 간다. joint_states 는 시험이 at() 으로 읽는다
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <utility>

#include "openarm_srf/arms/arms_config.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_engine/node.hpp"

namespace openarm::testing {

class FakeArm {
  using Goal = srf_engine::msgs::control::FollowJointTrajectoryGoal;
  using Feedback = srf_engine::msgs::control::FollowJointTrajectoryFeedback;
  using Result = srf_engine::msgs::control::FollowJointTrajectoryResult;

 public:
  explicit FakeArm(std::string joint = "joint") : joint_(std::move(joint)) {}
  [[nodiscard]] srf_engine::Context::Options viewer(const std::string& name) const {  // 이 팔에 붙는 화면의 App
    auto options = app(name);
    options.network.add_server("127.0.0.1", context.peer_network()->port());
    return options;
  }
  [[nodiscard]] openarm_srf::ArmsConfig config() const { return openarm_srf::ArmsConfig(srf_engine::Json::parse(R"({"controllers": {"left": [")" + joint_ + R"("]}})").value()); }
  [[nodiscard]] double at() const { return at_; }
  [[nodiscard]] double longest_step() const { return longest_; }
  [[nodiscard]] int cancelled() const { return cancelled_; }
  [[nodiscard]] bool torque() const { return torque_; }
  void refuse(bool on) { refuses_ = on; }
  [[nodiscard]] static std::string urdf(const std::string& joint) {
    return R"(<robot name="arm"><link name="a"/><link name="b"/><joint name=")" + joint + R"(" type="revolute"><parent link="a"/><child link="b"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>)";
  }
  void publish() {  // 관절 값 · 로봇의 글 · 진단
    using namespace srf_engine::msgs;
    JointState state;
    state.name = {joint_}, state.position = {at_}, state.effort = {9.5};
    node_.publish("joint_states", state);
    node_.publish("robot_description", String{urdf(joint_)}, srf_engine::QOS_LATCHED);
    DiagnosticStatus status;
    status.name = "OpenArm";
    status.values = {{"state", "active"}, {joint_ + "/torque", torque_ ? "on" : "off"}};
    DiagnosticArray said;
    said.status = {status};
    node_.publish("diagnostics", said, srf_engine::QOS_DIAGNOSTICS);
  }

 private:
  static srf_engine::Context::Options app(const std::string& name) {
    srf_engine::Context::Options options;
    options.name = name;
    options.executor_threads = 2;
    options.network.security = false;
    options.network.host = "127.0.0.1";
    options.network.port = 0;
    options.network.announce = false;
    options.network.trust_known_apps = true;
    return options;
  }

  // 새 목표가 앞 것을 대신한다 (진짜 제어기처럼)
  template <class Handle>
  Result walk(Handle& goal) {
    const int turn = ++turn_;
    const auto& last = goal.goal().trajectory.points.back();
    const double from = at_, to = last.positions.front(), seconds = last.time_from_start;
    longest_ = std::max<double>(longest_, std::abs(to - from));
    for (const auto begin = std::chrono::steady_clock::now();;) {
      if (goal.is_cancel_requested()) {
        ++cancelled_;
        break;
      }
      if (turn != turn_) break;
      const double part = std::min(1.0, std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count() / seconds);
      at_ = from + (to - from) * part;
      if (part >= 1.0) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return Result{};
  }

 public:
  srf_engine::Context context{app("arm")};

 private:
  std::string joint_;
  std::atomic<double> at_{0.0}, longest_{0.0};
  std::atomic<int> cancelled_{0}, turn_{0};
  std::atomic<bool> refuses_{false}, torque_{true};
  srf_engine::Node node_{context, "openarm"};
  srf_engine::ActionServer<Goal, Feedback, Result> controller_{context, "left/follow_joint_trajectory", [this](auto& goal) { return walk(goal); }, [this](const Goal&) { return !refuses_; }, 3};
  srf_engine::ServiceServer torque_service_ =
      node_.create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(joint_ + "/set_torque", [this](const srf_engine::msgs::SetBoolRequest& on) {
        torque_ = on.data;
        return srf_engine::msgs::SetBoolResponse{true, ""};
      });
};

}  // namespace openarm::testing
