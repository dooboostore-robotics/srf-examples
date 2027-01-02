#pragma once
// The controller (srf-control) that stands up, walks and sits down. cmd_vel → 16 joint targets, and the way it has gone → odom
//   body_pose (PoseStamped): where the plate shall be while it stands: position.z above the floor, the orientation = tilt and twist. As far as BodyLimits, the legs and the floor allow. To walk it goes back to level first. body_pose_state: where it is, from the joints
//   It starts limp: nothing moves until the service "stand" (or the parameter stand_at_start). "sit" puts the body on the floor; the motors keep their torque
//   "arm" (String: FL or FR) makes an arm of that front leg: the body moves over the other three feet, then it does what arm_joint_command (JointState, from the joint_trajectory_controller) says. "stand": it closes its hand and is a foot again
//   "lie": it sits down, and with the body on the floor all four legs are arms: they do what arm_joint_command says. "stand" or "sit": they are feet again
//   floor (PointCloud2, engine/walk/floor.hpp): how high it is ahead. When a person drives to a step or a thing on the floor that it can step over, it goes on by itself with the slow walk of climb.hpp. Too high or too deep: it stands, and "diagnostics" says by how much
//   Parameter policy: "gait", the walk written here, or "rl", what ml/rl_walk has learned (the folder policy_folder; without one it cannot be chosen). A person drives forward with it; for everything else it goes back to the gait, on even ground
//   legs_state (String): limp, changing, standing, walking, sitting, arm (the arm is free), lying (all four are)
//   After an E-STOP, and after a board was away, it is limp again: a person says "stand"
#include <array>
#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "engine/hardware/legs.hpp"
#include "engine/walk/body_limits.hpp"
#include "engine/walk/climb.hpp"
#include "engine/walk/floor.hpp"
#include "engine/walk/gait.hpp"
#include "engine/walk/learned_walk.hpp"
#include "srf_control/nodes/controller_node.hpp"
#include "srf_tf/tf_topics.hpp"

namespace chameleon {

class WalkControllerNode final : public srf_control::ControllerNode {
 public:
  // weight: N. apart: see legs_apart.hpp. tilted: told when the body tilts and when it is level again
  WalkControllerNode(srf_engine::Context& context, srf_engine::device::Control& control, const Legs& legs, const std::array<Leg, 4>& shapes, double weight, Climb::Apart apart, std::function<void(bool)> tilted = {}, std::string name = "walk_controller", std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~WalkControllerNode() override { shutdown(); }  // the board goes on with the last target: the chameleon stays as it is

 private:
  void update(double time, double period) override;
  [[nodiscard]] static double legs_weight(const std::array<Leg, 4>& shapes);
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
  void on_floor(const srf_engine::msgs::PointCloud2& message);
  void climb(const Velocity& velocity, double period);
  void learned(const Velocity& asked, double time);
  void tell_tilted(bool tilted);
  void publish_state();
  void publish_odometry(double time);
  void publish_body(double time);
  void measure_step();
  void publish_walk(double time);  // "diagnostics", the status Walk: step_length (m), speed (m/s), shape
  [[nodiscard]] GaitOptions options(const Velocity& wanted = {}) const;
  [[nodiscard]] bool is_wide() const;
  [[nodiscard]] double foresee(const Velocity& velocity, const GaitOptions& options) const;  // A: walks the next two steps in its head, and what the weaker board would give for that
  [[nodiscard]] srf_engine::msgs::TriggerResponse ask(State wanted);
  [[nodiscard]] srf_engine::msgs::TriggerResponse ask_arm(const std::string& leg);
  [[nodiscard]] Body on_three() const;

  const Legs& device_;
  const std::array<Leg, 4> shapes_;
  const double weight_;
  const std::function<void(bool)> tilted_;
  const BodyLimits limits_;
  Gait gait_;
  Climb steps_;
  bool climbing_ = false;
  PolicyFolder policy_;
  bool learned_ = false;           // it walks by policy_
  Known known_;                    // told: the joint targets of now
  double next_answer_ = 0.0;       // s, when policy_ is asked again
  double line_ = 0.0;              // rad, in odom: the way it shall go
  double over_ = 0.0;              // m, the plate over what the map says is under its feet
  std::shared_ptr<const FloorMap> seen_;
  std::array<double, 3> turning_{};  // rad/s, by both IMUs. mutex_
  double plate_ = 0.0;  // m, how high the plate is, in the frame of steps_: what the joints say. Under its weight it is lower than it shall be
  double floor_ = 0.0;  // m, how high the floor is where it walks: 0 where it began
  struct Ahead {
    std::shared_ptr<const FloorMap> map;
    bool rough = false;  // not even, so near that the next steps come there
    bool near = false;   // and no step is left before it
    bool even = false;   // everywhere around it
    double step = 0.0;   // m, how much higher (or lower, below 0) it is there
  } ahead_;              // mutex_
  srf_engine::Subscription<srf_engine::msgs::PointCloud2> floor_subscription_;
  std::optional<double> heading_;  // rad, in odom: where a person walks straight on to
  std::string blocked_;  // why it does not go on: "step" (too high or too deep), or as Climb::stuck()
  double blocked_step_ = 0.0;  // m
  srf_engine::Parameter<bool> stand_at_start_;
  srf_engine::Parameter<double> height_, sitting_height_, step_time_, swing_, step_length_, lift_, lean_, radius_, command_timeout_, sag_time_, odometry_scale_, stiffness_, speed_, spread_, pairs_step_time_, pairs_swing_, pairs_step_length_, pairs_lift_, pairs_radius_, pairs_ahead_;
  srf_engine::Parameter<std::int64_t> feet_;
  srf_engine::Parameter<std::string> shape_, which_walk_;
  std::array<std::array<std::shared_ptr<srf_engine::device::StateInterface>, 4>, 4> measured_, speeds_, currents_;
  std::array<std::array<std::shared_ptr<srf_engine::device::CommandInterface>, 4>, 4> commands_;
  std::array<std::shared_ptr<srf_engine::device::CommandInterface>, 4> grippers_;
  srf_engine::Subscription<srf_engine::msgs::Twist> command_subscription_, navigation_subscription_, pick_subscription_, teleop_subscription_;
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

  srf_engine::Subscription<srf_engine::msgs::Imu> imu_subscription_;
  std::mutex mutex_;  // tilt_, tilt_time_, command_, command_time_, navigation_time_, navigation_moves_, pick_time_, teleop_time_, aside_, aside_time_, wanted_body_, arm_wanted_, grip_wanted_, lie_wanted_, lie_grip_wanted_
  Velocity command_;
  double climb_ = 0.0;  // m/s
  double command_time_ = -1e18, navigation_time_ = -1e18, navigation_moves_ = -1e18, pick_time_ = -1e18, teleop_time_ = -1e18, aside_time_ = -1e18;
  std::array<double, 2> aside_{};  // to the front and to the left, the share of the top speed: away from what is near
  double middle_ = 0.0;                // the same to the left for a person who drives: to the middle of a passage. mutex_
  Body wanted_body_{}, body_{};
  bool still_ = true;  // the body is where it shall be
  std::optional<std::array<Point, 4>> tips_;  // one cycle ago, over the floor and level
  std::optional<std::array<double, 2>> stood_;  // m, where the front left foot stood before, as place_
  double stepped_ = 0.0;                        // m, its last step
  bool air_ = false;                            // it is in the air
  Place walked_;                                // place_ when publish_walk spoke last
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
  std::atomic<bool> roomy_{false};       // and there is room for the walk of a lizard
  bool lizard_ = false;                  // it walks with them: kLizard
  bool ends_ = false;                    // and it is about to stop that
  double long_ = 0.0;                    // 0 … 1: its steps grow from short to long
  double calm_ = 1.0;                    // less: a board was at its limit, so its steps are shorter for a while
  double fits_ = 1.0;                    // m, the longest step of which it expects that the boards can give it
  bool feels_ = false;                   // the IMU speaks
  double balance_ = 0.0;                 // 0 … 1, how much it answers to the tilt: fades in and out
  std::array<double, 2> tilt_{};         // rad, roll and pitch by the IMU, and when. mutex_
  double tilt_time_ = -1e18;
  std::atomic<bool> tight_{true};        // something is too near for wide feet: the costmap
  std::atomic<std::size_t> which_{0};    // the leg that is the arm, of kLegs
  std::atomic<bool> on_three_{false};    // it is not a foot yet, or not any more
  std::array<Angles, 4> from_{}, to_{};
  std::array<Angles, 4> sag_{};  // rad: what it makes up for of what the motors are still off although the weight was counted in
  double phase_ = 0.0, gather_time_ = 1.0, now_height_ = 0.0, last_odometry_ = -1e18, last_body_ = -1e18, last_walk_ = -1e18;
};

}  // namespace chameleon
