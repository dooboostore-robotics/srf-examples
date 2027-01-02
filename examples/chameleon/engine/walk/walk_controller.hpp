#pragma once
// The controller of srf-control that stands up, walks and sits down. cmd_vel → 16 joint targets, and the way it has gone → odom
//   body_pose (PoseStamped): where the plate shall be while it stands: position.z above the floor, the orientation = tilt and twist. As far as the legs reach. To walk it goes back to level first. body_pose_state: where it is, from the joints
//   It starts limp: nothing moves until the service "stand" (or the parameter stand_at_start). "sit" puts the body on the floor; the motors keep their torque
//   "arm" (String: FL or FR) makes an arm of that front leg: the body moves over the other three feet, then it does what arm_joint_command (JointState, from the joint_trajectory_controller) says. "stand": it closes its hand and is a foot again
//   "lie": it sits down, and with the body on the floor all four legs are arms: they do what arm_joint_command says. "stand" or "sit": they are feet again
//   legs_state (String): limp, changing, standing, walking, sitting, arm (the arm is free), lying (all four are)
//   After an E-STOP, and after a board was away, it is limp again: a person says "stand"
#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "engine/hardware/legs.hpp"
#include "engine/walk/gait.hpp"
#include "srf_control/controller.hpp"
#include "srf_tf/tf_topics.hpp"

namespace chameleon {

class WalkController final : public srf_control::Controller {
 public:
  // weight: N. tilted: told when the body tilts and when it is level again
  WalkController(const Legs& legs, const std::array<Leg, 4>& shapes, double weight, std::function<void(bool)> tilted = {}) : device_(legs), shapes_(shapes), weight_(weight), tilted_(std::move(tilted)), gait_(shapes) {}

  bool on_init(srf_control::ControllerContext& context) override;
  bool on_activate() override;
  bool on_deactivate() override;
  void update(double time, double period) override;
  [[nodiscard]] std::vector<std::string> command_interface_names() const override;
  [[nodiscard]] std::string type() const override { return "chameleon/WalkController"; }

 private:
  enum class State { Limp, Gather, Walk, Sit, Arm, Lie };  // Gather: the joints go to where the feet stand at the height of now. Walk: rises, stands, walks
  void gather(bool sit);
  void command(const std::array<Angles, 4>& joints, const std::array<double, 4>& loads, double period);
  using Body = std::array<double, 6>;  // m above the height it walks at, roll, pitch, yaw, m forward and to the left of the middle of the feet
  [[nodiscard]] std::array<std::optional<Angles>, 4> solve(const std::array<Point, 4>& feet, const Body& body) const;
  void on_body_pose(const srf_engine::msgs::PoseStamped& message);
  void free_arm(bool arm, const Body& wanted, std::array<Angles, 4>& joints, double period);
  void lie(double period);
  void measure(const std::array<double, 4>& loads);
  void on_costmap(const srf_engine::msgs::OccupancyGrid& map);
  void publish_state();
  void publish_odometry(double time);
  void publish_body(double time);
  [[nodiscard]] GaitOptions options(const Velocity& wanted = {}) const;
  [[nodiscard]] bool is_wide() const;
  [[nodiscard]] srf_engine::msgs::TriggerResponse ask(State wanted);
  [[nodiscard]] srf_engine::msgs::TriggerResponse ask_arm(const std::string& leg);
  [[nodiscard]] Body on_three() const;

  const Legs& device_;
  const std::array<Leg, 4> shapes_;
  const double weight_;
  const std::function<void(bool)> tilted_;
  Gait gait_;
  srf_engine::Parameter<bool> stand_at_start_;
  srf_engine::Parameter<double> height_, sitting_height_, step_time_, swing_, step_length_, lift_, lean_, radius_, command_timeout_, sag_time_, stiffness_, speed_, spread_, pairs_step_time_, pairs_swing_, pairs_step_length_, pairs_lift_, pairs_ahead_;
  srf_engine::Parameter<std::int64_t> feet_;
  srf_engine::Parameter<std::string> shape_;
  std::array<std::array<std::shared_ptr<srf_engine::device::StateInterface>, 4>, 4> measured_;
  std::array<std::array<std::shared_ptr<srf_engine::device::CommandInterface>, 4>, 4> commands_;
  std::array<std::shared_ptr<srf_engine::device::CommandInterface>, 4> grippers_;
  srf_engine::Subscription<srf_engine::msgs::Twist> command_subscription_, navigation_subscription_, pick_subscription_;
  srf_engine::Subscription<srf_engine::msgs::PoseStamped> body_subscription_;
  srf_engine::Subscription<srf_engine::msgs::JointState> arm_subscription_;
  struct Near {  // where it is on the costmap
    explicit Near(srf_engine::Node& node) : listener(buffer, node) {}
    srf_tf::Buffer buffer;
    srf_tf::TransformListener listener;
  };
  std::unique_ptr<Near> near_;
  srf_engine::Subscription<srf_engine::msgs::OccupancyGrid> costmap_subscription_;
  srf_engine::ServiceServer stand_service_, sit_service_, arm_service_, lie_service_;

  std::mutex mutex_;  // command_, command_time_, navigation_time_, pick_time_, aside_, aside_time_, wanted_body_, arm_wanted_, grip_wanted_, lie_wanted_, lie_grip_wanted_
  Velocity command_;
  double climb_ = 0.0;  // m/s
  double command_time_ = -1e18, navigation_time_ = -1e18, pick_time_ = -1e18, aside_time_ = -1e18;
  std::array<double, 2> aside_{};  // to the front and to the left, the share of the top speed: away from what is near
  Body wanted_body_{}, body_{};
  bool still_ = true;  // the body is where it shall be
  std::optional<std::array<Point, 4>> tips_;  // one cycle ago, over the floor and level
  Place place_, said_place_;  // on the floor, where the plate is, and where it was said to be last
  Angles arm_wanted_{}, arm_{}, arm_from_{};  // rad: as the topic says, as it is told to the motors, where it was when it had to become a foot
  double grip_wanted_ = 0.0, grip_ = 0.0;     // m
  std::array<Angles, 4> lie_wanted_{}, lie_{};  // the same of all four while it lies, and of their hands (m)
  std::array<double, 4> lie_grip_wanted_{}, lie_grip_{};
  double lying_ = 0.0;  // 0 the feet carry it … 1 it lies on the floor
  double begun_ = 0.0;  // 0 … 1: how much of what the arms are told they do already
  double free_ = 0.0, back_ = 0.0, back_time_ = 0.0;  // free_: 0 a foot … 1 an arm. back_: s since it goes back
  std::string said_;
  bool is_tilted_ = false;
  std::atomic<State> state_{State::Limp}, wanted_{State::Limp};
  double toward_ = GaitOptions{}.toward;  // rad, GaitOptions::toward
  std::atomic<bool> tight_{true};        // something is too near for wide feet: the costmap
  std::atomic<std::size_t> which_{0};    // the leg that is the arm, of kLegs
  std::atomic<bool> on_three_{false};    // it is not a foot yet, or not any more
  std::array<Angles, 4> from_{}, to_{};
  std::array<Angles, 4> sag_{};  // rad: what it makes up for of what the motors are still off although the weight was counted in
  double phase_ = 0.0, gather_time_ = 1.0, now_height_ = 0.0, last_odometry_ = -1e18, last_body_ = -1e18;
};

}  // namespace chameleon
