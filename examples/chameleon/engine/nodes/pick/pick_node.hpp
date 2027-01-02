#pragma once
// pick: finds the thing in front of it with the depth camera, walks up to it, nods until it is in the middle of the picture and measures it, walks the last steps and takes it with the front leg on the side where it stood. When it does not see it then, it goes back and tries again. stow: puts what it holds in the basket on its back.
//   It walks on four feet, and stands on three while the fourth one is an arm: a hand that holds something cannot be a foot, so after pick it stays where it is until stow.
//   Services pick, stow, pick_stop. Topic pick_status (String): "<phase>" or "<phase>: <why>". Phases: idle, look, near, aim, pick, holding, stow, stowed, failed, stopped
//   The thing: the nearest one within 1.5 m that stands alone on the floor and fits the hand: 2 … 6.5 cm wide, 5 … 15 cm high. What it is, it does not know
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/node.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace chameleon {

class PickNode final : public srf_engine::Node {
 public:
  explicit PickNode(srf_engine::Context& context, std::string name = "pick", std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~PickNode() override;
  void shutdown() override;

 private:
  using Point = srf_engine::msgs::Vector3;
  struct Thing {
    Point at;  // its middle, on the floor
    double wide = 0.0, high = 0.0;  // m
  };
  srf_engine::msgs::TriggerResponse start(const char* from, void (PickNode::*what)());  // from: the legs_state it begins in
  void run(void (PickNode::*what)());
  void pick();
  void stow();
  void phase(const std::string& name, const std::string& why = "");
  void wait(double seconds);
  // Each throws std::runtime_error with the reason when it cannot, and Stopped when a person stops it
  Thing look();
  void step(double ahead, double around);
  void near(Thing& thing, double x, bool watch);                             // walks until it is that far in front of the body. watch: turns to it, and the camera corrects where it is on the way
  void aim(Thing& thing);                                                    // stands, and looks straight at it
  void hold(double pitch);                                                   // how the body is tilted
  void stand_still();
  void legs(const std::string& service, const std::string& state);
  void hand(double pan, double grip);                                        // the arm up and folded, away from everything, turned to there
  void hand_to(const Point& tcp, double pitch, double grip, double speed);   // in base_link
  void grip(double opening);                                                 // where the hand is
  void move(srf_manipulation::MoveGroupGoal goal);
  [[nodiscard]] bool holds();
  [[nodiscard]] std::optional<Thing> see(const std::string& frame, double newer_than, const std::optional<Point>& about = std::nullopt, double within = 0.15);  // the nearest one, or the one at this place
  [[nodiscard]] srf_engine::msgs::Transform where(const std::string& frame, const std::string& of);

  srf_engine::Parameter<double> hold_current_;
  srf_tf::Buffer tf_;
  srf_tf::TransformListener listener_;
  srf_engine::ActionClient<srf_manipulation::MoveGroupGoal, srf_manipulation::MoveGroupFeedback, srf_manipulation::MoveGroupResult> left_, right_;
  srf_engine::Subscription<srf_engine::msgs::PointCloud2> cloud_subscription_;
  srf_engine::Subscription<srf_engine::msgs::JointState> joints_subscription_;
  srf_engine::Subscription<srf_engine::msgs::String> legs_subscription_;
  srf_engine::Subscription<srf_engine::msgs::PoseStamped> body_subscription_;
  srf_engine::ServiceServer pick_, stow_, stop_;

  std::mutex mutex_;  // cloud_, current_, finger_, legs_, body_, leg_
  std::shared_ptr<const srf_engine::msgs::PointCloud2> cloud_;
  double current_ = 0.0, finger_ = 0.0;  // A, m: of the gripper
  std::string legs_, phase_;
  srf_engine::msgs::Transform body_;  // the plate over the floor, its tilt included: that is not in TF
  srf_manipulation::MoveGroupGoal last_;  // what the arm was told
  double high_ = 0.0;  // m, what pick took
  std::string leg_ = "FL";  // the one that takes it, or FR
  double side_ = 1.0;       // FL 1, FR -1: the same to the other side
  std::mutex thread_mutex_;
  std::thread thread_;
  std::atomic<bool> running_{false}, stopping_{false};
};

}  // namespace chameleon
