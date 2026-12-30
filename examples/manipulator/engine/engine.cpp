#include "engine/engine.hpp"

#include <filesystem>
#include <map>
#include <stdexcept>
#include <utility>

#include "engine/controllers/rl_reach_controller.hpp"
#include "engine/gripper_mask.hpp"
#include "opencr_srf/nodes/e_stop_node.hpp"
#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/nodes/torque_node.hpp"
#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/opencr_base_hardware.hpp"
#include "realsense_srf/nodes/realsense_node.hpp"
#include "realsense_srf/realsense_base_hardware.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "srf_manipulation/nodes/move_group_node.hpp"
#include "srf_manipulation/nodes/moveit_executor_node.hpp"
#include "srf_manipulation/nodes/moveit_planner_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/esdf_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"
#include "srf_tf/tf_topics.hpp"

namespace manipulator {

namespace {
using Params = std::map<std::string, srf_engine::ParamValue>;
using Strings = std::vector<std::string>;

class FixedBaseNode final : public srf_engine::Node {  // map = odom = 팔의 밑동: 바퀴가 없으니 늘 그 자리다
 public:
  explicit FixedBaseNode(srf_engine::Context& context) : Node(context, "fixed_base"), tf_(*this) {
    std::vector<srf_engine::msgs::TransformStamped> frames(2);
    frames[0].header.frame_id = "map", frames[0].child_frame_id = "odom";
    frames[1].header.frame_id = "odom", frames[1].child_frame_id = "base_footprint";
    tf_.send_transform(frames);
  }

 private:
  srf_tf::StaticTransformBroadcaster tf_;
};
}  // namespace

Engine::Engine(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, realsense_srf::RealSenseBaseHardware* camera, const EngineOptions& o) : context_(context) {
  const auto add = [this](std::unique_ptr<srf_engine::Node> node) { nodes_.push_back(std::move(node)); };
  const auto section = [&o](const char* name, Params more = {}) {
    auto out = srf_engine::to_parameters(o.manipulation[name]);
    out.merge(more);
    return out;
  };

  // 모터 보드와 제어기. 팔의 명령은 한 번에 한 제어기만 쥔다
  const Strings joints{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  auto opencr_node = std::make_unique<opencr_srf::OpenCrNode>(context, opencr, "opencr");
  Params controllers{{"update_rate", 100.0},
                     {"controller_plugins", Strings{"joint_state_broadcaster", "joint_trajectory_controller", "arm_command_controller", "rl_reach_controller"}},
                     {"joint_state_broadcaster.type", std::string("joint_state_broadcaster/JointStateBroadcaster")},
                     {"joint_state_broadcaster.joints", Strings{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint", "gripper_right_joint"}},
                     {"joint_trajectory_controller.type", std::string("joint_trajectory_controller/JointTrajectoryController")},
                     {"joint_trajectory_controller.joints", joints},
                     {"joint_trajectory_controller.goal_time_tolerance", 0.5},
                     {"arm_command_controller.type", std::string("forward_command_controller/ForwardCommandController")},
                     {"arm_command_controller.joints", joints},
                     {"arm_command_controller.command_topic", std::string("arm_joint_command")},
                     {"arm_command_controller.auto_activate", false},
                     {"rl_reach_controller.type", std::string(RlReachController::kType)},
                     {"rl_reach_controller.auto_activate", false},
                     {"rl_reach_controller.robot_description", o.robot_description}};
  for (auto& [name, value] : section("rl_reach")) controllers["rl_reach_controller." + name] = value;
  if (auto& policy = std::get<std::string>(controllers.at("rl_reach_controller.policy")); !policy.empty()) {
    policy = (std::filesystem::path(o.configs_directory) / policy).lexically_normal().string();
    if (!std::filesystem::exists(policy + "/policy.yaml")) policy.clear();  // 아직 안 가르쳤다: rl_reach_controller 를 켤 때 거절한다
  }
  auto registry = srf_control::builtin_controllers();
  registry.add(RlReachController::kType, [] { return std::make_unique<RlReachController>(); });
  auto manager = std::make_unique<srf_control::ControllerManagerNode>(context, "controller_manager", std::move(controllers), opencr_node->control(), std::move(registry));
  context_.devices().set_control_hook([manager = manager.get()](double time, double period) { manager->update(time, period); }, 0.01);
  add(std::move(manager));
  add(std::move(opencr_node));
  add(std::make_unique<opencr_srf::EStopNode>(context, opencr));
  add(std::make_unique<opencr_srf::TorqueNode>(context, opencr));
  add(std::make_unique<FixedBaseNode>(context));
  add(std::make_unique<srf_tf::RobotStatePublisherNode>(context, "robot_state_publisher", Params{{"robot_description", o.robot_description}}));

  // 손목 카메라와 3D 지도 둘: 계획기의 것 (esdf) 과 화면의 것 (map_surface)
  if (camera != nullptr) {
    auto wrist = std::make_unique<realsense_srf::RealSenseNode>(context, *camera, "realsense", Params{{"pointcloud", true}, {"pointcloud_period", 0.2}, {"mask_shadow", 0.1}});
    if (!o.gripper_mask.empty())  // 그리퍼는 깊이의 최소 거리보다 가까워 점이 없다: 그 뒤의 점에 그리퍼 색이 칠해지지 않게 뺀다
      wrist->set_mask_provider([mask = GripperMask(o.gripper_mask)](const srf_tf::Buffer& tf, double stamp) { return mask.at(tf.lookup_transform("link5", "gripper_left_link", stamp).transform.translation.y - 0.021); });
    add(std::move(wrist));
    add(std::make_unique<srf_point_cloud_reconstruction::EsdfNode>(context, "esdf", section("esdf")));
    add(std::make_unique<srf_point_cloud_reconstruction::PointCloudReconstructionNode>(context, "point_cloud_reconstruction", section("reconstruction")));
  }

  // MoveIt: 계획 · 실행 · 목표
  const Params arm = section("arm");
  auto planner = section("moveit_planner", arm);
  planner["robot_description_semantic"] = o.robot_description_semantic;
  if (camera == nullptr) planner["read_esdf_world"] = false;
  add(std::make_unique<srf_manipulation::MoveItPlannerNode>(context, "moveit_planner", std::move(planner)));
  add(std::make_unique<srf_manipulation::MoveItExecutorNode>(context, "moveit_executor"));
  add(std::make_unique<srf_manipulation::MoveGroupNode>(context, "move_group", section("move_group", arm)));
  add(std::make_unique<srf_engine::nodes::DiagnosticAggregatorNode>(context));
}

Engine::~Engine() {
  stop();
  while (!nodes_.empty()) nodes_.pop_back();  // 만든 차례의 반대로
}

void Engine::start() {
  if (!context_.devices().start()) throw std::runtime_error("제어 루프를 시작하지 못했다");
  started_ = true;
}

void Engine::stop() {
  if (!started_) return;
  started_ = false;
  context_.devices().stop();
}

}  // namespace manipulator
