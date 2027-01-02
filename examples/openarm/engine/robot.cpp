#include "engine/robot.hpp"

#include <stdexcept>
#include <utility>

#include "engine/nodes/arm_controller_node.hpp"
#include "openarm_srf/nodes/openarm_node.hpp"
#include "opencr_srf/nodes/e_stop_node.hpp"
#include "srf_control/nodes/joint_state_broadcaster_node.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"
#include "srf_tf/tf_topics.hpp"

namespace openarm {

Robot::Robot(srf_engine::Context& context, openarm_srf::OpenArmBaseHardware& device, const openarm_srf::ArmsConfig& arms, const openarm_srf::ArmCheck& check, Start start) : context_(context) {
  using Params = std::map<std::string, srf_engine::ParamValue>;
  using Strings = std::vector<std::string>;
  if (start != Start::ReadOnly) device.set_guard(check.guard(device.joints()));  // 장치가 돌기 전에
  auto motors = std::make_unique<openarm_srf::OpenArmNode>(context, device, "openarm", Params{{"autostart_node", start == Start::Active}});
  using State = srf_engine::msgs::lifecycle_msgs::State;
  if (start != Start::Active && !motors->configure()) throw std::runtime_error("the arms cannot be read: " + motors->state_reason());
  if (start == Start::Active && motors->get_current_state().id != State::PRIMARY_STATE_ACTIVE) throw std::runtime_error("the arms got no torque: " + motors->state_reason());
  Strings joints;
  for (const auto& joint : device.joints()) joints.push_back(joint.name);
  const double rate = 1.0 / openarm_srf::kCycle;
  auto& control = motors->control();
  nodes_.push_back(std::move(motors));
  nodes_.push_back(std::make_unique<srf_control::JointStateBroadcasterNode>(context, control, "joint_state_broadcaster", Params{{"update_rate", rate}, {"joints", joints}}));
  for (const auto& [name, controller] : arms.controllers()) {  // 모터에 쓰는 것은 검사하는 이것뿐이다
    if (start == Start::ReadOnly) break;
    nodes_.push_back(std::make_unique<ArmControllerNode>(context, control, name, Params{{"update_rate", rate}, {"joints", controller.joints}}, device, check));
  }
  nodes_.push_back(std::make_unique<opencr_srf::EStopNode>(context, device));
  nodes_.push_back(std::make_unique<srf_tf::RobotStatePublisherNode>(context, "robot_state_publisher", Params{{"robot_description", arms.urdf()}}));
  if (arms.root_frame().empty()) return;
  auto fixed = std::make_unique<srf_engine::Node>(context, "fixed_base");
  srf_engine::msgs::TransformStamped frame;
  frame.header.frame_id = "map", frame.child_frame_id = arms.root_frame();
  srf_tf::StaticTransformBroadcaster(*fixed).send_transform(frame);
  nodes_.push_back(std::move(fixed));
}

Robot::~Robot() {
  context_.devices().stop();
  while (!nodes_.empty()) nodes_.pop_back();  // 만든 차례의 반대로
}

void Robot::start() {
  if (!context_.devices().start()) throw std::runtime_error("the control loop did not start");
}

}  // namespace openarm
