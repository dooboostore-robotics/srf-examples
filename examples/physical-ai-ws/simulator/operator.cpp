#include "operator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_manipulation/arm_chain.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"

namespace physical_ai::sim {

using srf_engine::msgs::Pose2D;

namespace {
Pose2D compose(const Pose2D& a, const Pose2D& b) {
  return {a.x + std::cos(a.theta) * b.x - std::sin(a.theta) * b.y, a.y + std::sin(a.theta) * b.x + std::cos(a.theta) * b.y, a.theta + b.theta};
}
double mix(double a, double b, double t) { return a + (b - a) * t; }
}  // namespace

Operator::Operator(Simulation& sim, std::vector<KeyFrame> script, bool arm, bool push, std::function<std::vector<KeyFrame>()> look)
    : sim_(sim), script_(std::move(script)), arm_(arm), push_(push), look_(std::move(look)) {
  subscription_ = sim_.follower().app->context().topics().subscribe<srf_engine::msgs::String>("leader_follower/state", [this](const srf_engine::msgs::String& m) { state_ = m.data; }, srf_engine::QOS_LATCHED);
  const auto joints = sim_.leader().body->arm_state().position;
  std::copy_n(joints.begin(), grabbed_.size(), grabbed_.begin());
  base_ = sim_.leader().body->pose;
  stage_time_ = sim_.time();
  Simulation::set(sim_.leader(), "arm/set_torque", false);  // 손이 잡고 있는 채로 끈다
  if (push_) Simulation::set(sim_.leader(), "wheel/set_torque", false);
}

Operator::~Operator() { subscription_.cancel(); }

void Operator::let_go() { sim_.leader().body->guide(std::nullopt); }

void Operator::step() {
  const double t = sim_.time() - stage_time_;
  Hand hand;
  hand.arm = grabbed_;
  Pose2D base{};
  const auto enter = [&](Stage stage) { stage_ = stage, stage_time_ = sim_.time(); };
  switch (stage_) {
    case Stage::Grab:  // 토크 상태가 팔로워에 닿기를 기다렸다가 켠다
      if (t < 0.3) break;
      if (arm_) {
        if (const auto r = Simulation::set(sim_.follower(), "leader_follower/enable_arm", true); !r.success) error_ = r.message;
      }
      if (push_) {
        if (const auto r = Simulation::set(sim_.follower(), "leader_follower/enable_base", true); !r.success) error_ = r.message;
      }
      enter(Stage::Align);
      break;
    case Stage::Align: {  // home 으로 옮기고, 팔로워가 다 맞출 때까지 기다린다
      const double s = std::clamp(t / 2.0, 0.0, 1.0);
      for (std::size_t i = 0; i < hand.arm.size(); ++i) hand.arm[i] = mix(grabbed_[i], kHome[i], s * s * (3.0 - 2.0 * s));
      if (t >= 2.5 && (!arm_ || state_.find("\"arm\":\"follow\"") != std::string::npos)) enter(Stage::Play);
      if (t > 15.0) error_ = "팔로워가 리더 자세로 맞추지 못했다: " + state_, enter(Stage::Done);
      break;
    }
    case Stage::Play:
    case Stage::Done: {
      KeyFrame from{0.0, kHome, {}};
      double left = stage_ == Stage::Done ? 1e18 : t;
      for (const auto& key : script_) {
        const double s = std::clamp(left / key.duration, 0.0, 1.0), k = s * s * (3.0 - 2.0 * s);
        for (std::size_t i = 0; i < hand.arm.size(); ++i) hand.arm[i] = mix(from.arm[i], key.arm[i], k);
        base = {mix(from.base.x, key.base.x, k), mix(from.base.y, key.base.y, k), mix(from.base.theta, key.base.theta, k)};
        if (left < key.duration) break;
        left -= key.duration, from = key;
      }
      if (script_.empty()) hand.arm = kHome;
      double total = 0.0;
      for (const auto& key : script_) total += key.duration;
      if (stage_ == Stage::Play && t >= total) {
        if (look_) {
          const auto more = std::exchange(look_, {})();
          script_.insert(script_.end(), more.begin(), more.end());
        } else {
          enter(Stage::Done);
        }
      }
      break;
    }
  }
  if (push_) hand.base = compose(base_, base);
  sim_.leader().body->guide(hand);
}

std::vector<KeyFrame> pick_script(const Pose2D& target, const Pose2D& base) {
  std::string error;
  auto chain = srf_manipulation::ArmChain::from_urdf(
      srf_engine::parse_urdf(srf_simulator::robots::robot_description("robotis/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf")), "base_footprint",
      "end_effector_link", {"joint1", "joint2", "joint3", "joint4"}, error);
  if (!chain) throw std::runtime_error("팔 URDF: " + error);
  using Arm = srf_simulator::robots::robotis::OpenManipulatorX;
  std::copy_n(Arm::kLower.begin(), 4, chain->lower.begin());
  std::copy_n(Arm::kUpper.begin(), 4, chain->upper.begin());
  constexpr double kShoulder = -0.080;  // joint1 축 (base_footprint 에서 x)
  const double reach = std::hypot(target.x - kShoulder, target.y), yaw = std::atan2(target.y, target.x - kShoulder);
  std::array<double, 4> seed{Operator::kHome[0], Operator::kHome[1], Operator::kHome[2], Operator::kHome[3]};
  const auto at = [&](double back, double z, double gripper) {
    std::array<double, 4> q{};
    const double r = reach - back;
    if (!chain->ik({kShoulder + r * std::cos(yaw), r * std::sin(yaw), z}, 0.0, seed, q, error)) throw std::runtime_error("팔이 닿지 않는다: " + error);
    seed = q;
    return Joints{q[0], q[1], q[2], q[3], gripper};
  };
  constexpr double kOpen = 0.019, kClosed = -0.010;
  const double grasp = PhysicalAiWorld::kDeskTop + 0.045;
  const Joints before = at(0.07, grasp, kOpen), around = at(0.0, grasp, kOpen);
  Joints closed = around;
  closed[4] = kClosed;
  const Joints lifted = at(0.02, grasp + 0.09, kClosed);
  return {{2.0, before, base}, {1.5, around, base}, {0.3, around, base}, {0.8, closed, base}, {0.4, closed, base}, {1.5, lifted, base}, {1.0, lifted, base}};
}

void append_turn(std::vector<KeyFrame>& script, double turn, double seconds) {
  KeyFrame key = script.empty() ? KeyFrame{0.0, Operator::kHome, {}} : script.back();
  key.duration = seconds, key.base.theta += turn;
  script.push_back(key);
}

void append_drive(std::vector<KeyFrame>& script, double distance, double seconds) {
  KeyFrame key = script.empty() ? KeyFrame{0.0, Operator::kHome, {}} : script.back();
  key.duration = seconds, key.base = compose(key.base, {distance, 0.0, 0.0});
  script.push_back(key);
}

}  // namespace physical_ai::sim
