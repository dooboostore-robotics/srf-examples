#pragma once
// Poses and little shows while it stands: the service `pose` (String: the name) → body_pose. For "wave" and "salute" a front leg is an arm, and for the shows on the floor all four are.
//   Poses, it stays like that: level, tall, low, bow, look_up, lean_left, lean_right, twist_left, twist_right. Shows, level again at the end: push_ups, shake, wave, salute, and the dances with their music (dances.hpp)
//   The next name takes over from the last one, so "level" stops a show. So does walking (but not the steps of a dance, cmd_vel_show), sitting down, and the pick node
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "engine/nodes/poses/dances.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_engine/node.hpp"

namespace chameleon {

class PosesNode final : public srf_engine::Node {
 public:
  explicit PosesNode(srf_engine::Context& context, std::string name = "poses");
  ~PosesNode() override { shutdown(); }

  static const std::map<std::string, Show>& poses();  // the dances too

 private:
  using Goal = srf_engine::msgs::control::FollowJointTrajectoryGoal;
  using Arm = srf_engine::ActionClient<Goal, srf_engine::msgs::control::FollowJointTrajectoryFeedback, srf_engine::msgs::control::FollowJointTrajectoryResult>;
  srf_engine::msgs::TriggerResponse start(const std::string& name);  // also in the middle of another one: that one ends
  srf_engine::msgs::TriggerResponse begin(const std::string& name);
  srf_engine::msgs::TriggerResponse stop();
  void go_on();
  void play();
  void arm_on(const std::string& legs);
  void floor_on(const std::string& legs);

  std::array<Arm, 2> arms_;  // FL, FR
  srf_engine::Subscription<srf_engine::msgs::String> legs_subscription_, pick_subscription_;
  srf_engine::Subscription<srf_engine::msgs::Twist> teleop_subscription_, navigation_subscription_;
  srf_engine::ServiceServer pose_;
  std::mutex mutex_;  // all below
  std::string legs_, pick_, wanted_;  // wanted_: begins when it stands
  double wanted_until_ = 0.0;
  const Show* show_ = nullptr;
  std::size_t next_ = 0;
  std::array<std::size_t, 2> next_note_{};
  std::array<double, 2> note_due_{};
  srf_engine::msgs::Twist walk_;  // of the step it is at
  double due_ = 0.0;  // of the next step; of an arm and on the floor: no later than this
  enum class Part { Steps, Freeing, Moving, Lying, Floor } part_ = Part::Steps;
  bool salutes_ = false;  // or waves
  double began_ = 0.0;
  decltype(std::declval<Arm&>().send_goal(Goal{})) moving_;
};

}  // namespace chameleon
