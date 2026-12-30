#pragma once
// 시뮬레이터 하나를 열고 앱에 말로 시킨다: 둘러보기 · MoveIt 으로 가기 · 배운 정책으로 가기 · 제어기 바꾸기. 결과는 참값으로 잰다. tools/ 와 tests/ 가 같이 쓴다
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include "engine/app.hpp"
#include "engine/controllers/rl_reach_controller.hpp"
#include "simulator/simulation.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/controller_manager_msgs.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_manipulation/arm_chain.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_simulator/runner.hpp"

namespace manipulator::tools {

inline constexpr const char *kTrajectory = "joint_trajectory_controller", *kPolicy = "rl_reach_controller";

class Bench {
 public:
  using Clock = std::chrono::steady_clock;
  using Result = srf_manipulation::MoveGroupResult;
  // 목표 하나의 결과. 도착 = 손끝 5 mm · 숙인 각 3° 안에 들어와 끝까지 머문다 (ml/rl_reach/evaluate.py 와 같다)
  struct Reached {
    bool arrived = false;
    double seconds = 0.0, off_mm = 0.0, off_deg = 0.0, fastest = 0.0;  // 마지막으로 벗어나 있던 때 · 남은 거리 · 남은 각 · 가장 빠른 관절 (rad/s)
  };

  Bench(sim::SimulationOptions options, double speed)
      : config_(options.config), simulation_(std::move(options)), node_(simulation_.app().context(), "bench"), client_(node_, srf_manipulation::MOVE_ACTION),
        target_(node_.create_publisher<srf_engine::msgs::PoseStamped>(std::string(kPolicy) + "/target_pose", srf_engine::QOS_COMMAND)) {
    std::string error;
    const auto urdf = engine_options(srf_engine::AppConfig::load(config_), config_, "manipulation_simulator").robot_description;
    const auto chain = srf_manipulation::ArmChain::from_urdf(srf_engine::parse_urdf(urdf), "base_link", "end_effector_link", {"joint1", "joint2", "joint3", "joint4"}, error);
    if (!chain) throw std::runtime_error(error);
    chain_ = *chain;
    node_.subscribe<srf_engine::msgs::String>("moveit_status", [this](const srf_engine::msgs::String& m) { std::lock_guard<std::mutex> lock(mutex_); status_ = m.data; }, srf_engine::QOS_DEFAULT);
    node_.subscribe<srf_engine::msgs::JointState>("joint_states", [this](const srf_engine::msgs::JointState& m) { std::lock_guard<std::mutex> lock(mutex_); watch(m); }, srf_engine::QOS_DEFAULT);
    simulation_.start();
    simulation_.simulator().runner().set_speed(speed);
    for (const auto began = Clock::now(); now() == 0.0; std::this_thread::sleep_for(std::chrono::milliseconds(10)))
      if (since(began) > 20.0) throw std::runtime_error("joint_states 가 안 온다");
  }

  static double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }
  [[nodiscard]] const srf_manipulation::ArmChain& chain() const { return chain_; }
  [[nodiscard]] srf_engine::Node& node() { return node_; }

  // 둘러보고 3D 지도를 쌓는다
  std::string look_around() {
    for (const auto began = Clock::now(); since(began) < 180.0; std::this_thread::sleep_for(std::chrono::milliseconds(100))) {
      std::unique_lock<std::mutex> lock(mutex_);
      if (status_.rfind("둘러보기 끝", 0) == 0) return status_;
      const bool failed = status_.rfind("둘러보기 실패", 0) == 0;
      if (failed && status_.find(": 0 자세") == std::string::npos) return status_;
      if (!failed && status_.rfind("둘러보기", 0) == 0) continue;  // 도는 중
      status_.clear(), lock.unlock();  // 켠 직후에는 관절 · 3D 지도가 아직 없다: 다시 부른다
      (void)node_.call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("move_group/look_around", {true});
    }
    return "시간 초과";
  }

  // MoveIt 으로
  Result go(const Joints& to, const char* planner, bool plan_only = false) {
    srf_manipulation::MoveGroupGoal goal;
    goal.joint_goal.assign(to.begin(), to.end()), goal.planner_id = planner, goal.plan_only = plan_only;
    goal.cartesian = std::string(planner) == "srf_moveit/CartesianPlanner";
    const auto handle = client_.send_goal(goal)->result(120.0);
    if (const auto* result = std::any_cast<Result>(&handle.result)) return *result;
    Result none;
    none.error_code = Result::UNKNOWN, none.error_msg = "답이 없다";
    return none;
  }
  void see(bool on) { node_.context().parameters().set("moveit_planner", "read_esdf_world", on); }

  // 제어기 바꾸기: 끄고 켜는 것이 한 번에 된다
  bool switch_to(const std::string& on, const std::string& off) {
    using namespace srf_engine::msgs::controller_manager_msgs;
    SwitchControllerRequest request;
    request.start_controllers = {on}, request.stop_controllers = {off}, request.strictness = 1;
    return node_.call_service<SwitchControllerRequest, SwitchControllerResponse>("controller_manager/switch_controller", request).ok;
  }
  // 못 읽는 폴더면 던진다 (ParameterRejectedError). 쓰던 정책은 그대로다
  void use_policy(const std::string& folder) { node_.context().parameters().set("controller_manager", std::string(kPolicy) + ".policy", folder); }

  // 배운 정책으로 (kPolicy 가 켜져 있어야 한다): 시뮬 시간 seconds 동안 보고 끝을 잰다
  Reached reach(const Joints& to, double seconds) {
    const auto tip = chain_.tcp(to);
    srf_engine::msgs::PoseStamped message;
    message.header.frame_id = "base_link";
    message.pose.position = {tip.x, tip.y, tip.z};
    message.pose.orientation = srf_engine::math::from_rpy(0.0, pitch(to), to[0]);
    begin(to);
    target_.publish(message);
    while (now() < began_ + seconds) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    return end();
  }
  // 같은 자로 MoveIt 을
  Reached go_measured(const Joints& to, const char* planner, double seconds) {
    begin(to);
    if (go(to, planner).error_code != 0) return end();
    while (now() < began_ + seconds) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    return end();
  }

  // 닿는 자세 하나 (ml/rl_reach/env_cfg.py 의 CommandCfg 와 같은 범위)
  Joints sample(std::mt19937& random) const {
    constexpr Joints low{-1.57, -1.1, -0.6, -0.6}, high{1.57, 0.6, 1.0, 1.5};
    for (;;) {
      Joints q;
      for (std::size_t i = 0; i < q.size(); ++i) q[i] = std::uniform_real_distribution<double>(low[i], high[i])(random);
      const auto tip = chain_.tcp(q);
      if (tip.z > 0.05 && std::hypot(tip.x - 0.012, tip.y) > 0.10) return q;
    }
  }

  [[nodiscard]] double off(const Joints& goal) {  // 가장 많이 남은 관절 (참값, rad)
    const Joints q = joints();
    double most = 0.0;
    for (std::size_t i = 0; i < goal.size(); ++i) most = std::max(most, std::abs(q[i] - goal[i]));
    return most;
  }
  [[nodiscard]] std::string touched() {
    std::string out;
    for (const auto& touch : simulation_.take_touched()) out += (out.empty() ? "" : ",") + touch;
    return out;
  }

 private:
  static double pitch(const Joints& q) { return q[1] + q[2] + q[3]; }
  Joints joints() {
    const auto q = simulation_.arm().joint_positions();
    return {q.at("joint1"), q.at("joint2"), q.at("joint3"), q.at("joint4")};
  }
  double now() {
    std::lock_guard<std::mutex> lock(mutex_);
    return now_;
  }
  void begin(const Joints& to) {
    std::lock_guard<std::mutex> lock(mutex_);
    goal_ = to, began_ = now_, reached_ = {};
  }
  Reached end() {
    std::lock_guard<std::mutex> lock(mutex_);
    return reached_;
  }
  void watch(const srf_engine::msgs::JointState& state) {  // mutex_ 를 쥐고
    now_ = state.header.stamp;
    const Joints q = joints();
    const auto tip = chain_.tcp(q), want = chain_.tcp(goal_);
    reached_.off_mm = 1000.0 * std::hypot(tip.x - want.x, tip.y - want.y, tip.z - want.z);
    reached_.off_deg = std::abs(pitch(q) - pitch(goal_)) * 180.0 / 3.14159265358979323846;
    reached_.arrived = reached_.off_mm < 5.0 && reached_.off_deg < 3.0;
    if (!reached_.arrived) reached_.seconds = now_ - began_;
    for (std::size_t i = 0; i < std::min(state.name.size(), state.velocity.size()); ++i)
      if (state.name[i].rfind("joint", 0) == 0) reached_.fastest = std::max(reached_.fastest, std::abs(state.velocity[i]));
  }

  std::string config_;
  sim::Simulation simulation_;
  srf_manipulation::ArmChain chain_;
  srf_engine::Node node_;
  srf_engine::ActionClient<srf_manipulation::MoveGroupGoal, srf_manipulation::MoveGroupFeedback, Result> client_;
  srf_engine::Publisher<srf_engine::msgs::PoseStamped> target_;
  std::mutex mutex_;  // 아래 전부
  std::string status_;
  Joints goal_{};
  double now_ = 0.0, began_ = 0.0;  // 시뮬 시간 (s)
  Reached reached_;
};

}  // namespace manipulator::tools
