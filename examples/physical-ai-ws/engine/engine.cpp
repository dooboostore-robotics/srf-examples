#include "engine.hpp"
#include "gripper_mask.hpp"

#include <memory>
#include <string_view>
#include <utility>

#include "lds03_srf/hardware/lds_base_hardware.hpp"
#include "lds03_srf/nodes/lds03_node.hpp"
#include "opencr_srf/nodes/e_stop_node.hpp"
#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/nodes/torque_node.hpp"
#include "opencr_srf/devices/control/opencr_control.hpp"
#include "opencr_srf/hardware/opencr_base_hardware.hpp"
#include "realsense_srf/nodes/realsense_node.hpp"
#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#include "srf_control/nodes/diff_drive_controller_node.hpp"
#include "srf_control/nodes/forward_command_controller_node.hpp"
#include "srf_control/nodes/joint_state_broadcaster_node.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "srf_mux/nodes/twist_mux_node.hpp"
#include "srf_nav/nodes/collision_monitor_node.hpp"
#include "srf_teleop/nodes/leader_follower_node.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"
#include "srf_tf/tf_topics.hpp"

namespace physical_ai {

namespace {
// 토크 상태를 내는 쪽 (opencr-srf) 과 듣는 쪽 (srf-teleop) 은 서로 모른다. 둘을 잇는 여기서 약속이 같은지 본다
static_assert(std::string_view(opencr_srf::ARM_TORQUE_STATE_TOPIC_NAME) == srf_teleop::ARM_TORQUE_STATE_TOPIC_NAME);
static_assert(std::string_view(opencr_srf::WHEEL_TORQUE_STATE_TOPIC_NAME) == srf_teleop::WHEEL_TORQUE_STATE_TOPIC_NAME);
static_assert(std::string_view(opencr_srf::E_STOP_TOPIC_NAME) == srf_teleop::E_STOP_TOPIC_NAME);
static_assert(opencr_srf::QOS_TORQUE_STATE.lifespan == srf_teleop::QOS_TORQUE_STATE.lifespan);

using Params = std::map<std::string, srf_engine::ParamValue>;
using Strings = std::vector<std::string>;

class StartPoseNode final : public srf_engine::Node {  // 고정 TF map → odom
 public:
  StartPoseNode(srf_engine::Context& context, const srf_engine::msgs::Pose2D& start) : Node(context, "start_pose"), tf_(*this) {
    srf_engine::msgs::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = "odom";
    transform.transform.translation = {start.x, start.y, 0.0};
    transform.transform.rotation = srf_engine::math::from_yaw(start.theta);
    tf_.send_transform(transform);
  }

 private:
  srf_tf::StaticTransformBroadcaster tf_;
};
}  // namespace

std::vector<std::string> recorded_topics() {
  return {"leader/joint_states", "leader_follower/state", "joint_states", "arm_joint_command", "arm/torque_state", "hardware/e_stop", "hardware/e_stop_level", "cmd_vel", "odom", "scan",
          "camera/color/image_raw", "camera/color/camera_info", "camera/depth/image_rect_raw", "camera/depth/camera_info", "desk_camera/color/image_raw", "desk_camera/color/camera_info", "tf", "tf_static", "robot_description"};
}

Engine::Engine(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, lds03_srf::LdsBaseHardware* lidar, realsense_srf::RealSenseBaseHardware* camera, realsense_srf::RealSenseBaseHardware* desk_camera,
               srf_engine::Context* leader, const EngineOptions& o)
    : context_(context) {
  const auto add = [this](std::unique_ptr<srf_engine::Node> node) { nodes_.push_back(std::move(node)); };

  // OpenCR (바퀴 · 팔 · IMU) + 컨트롤러 (recycling-ws · multi-control-ws 와 같은 이름 · 값)
  auto opencr_node = std::make_unique<opencr_srf::OpenCrNode>(context, opencr, "opencr", Params{{"wheel_radius", o.wheel_radius}, {"wheel_separation", o.wheel_separation}});
  auto& base = opencr_node->control();
  add(std::move(opencr_node));
  add(std::make_unique<srf_control::JointStateBroadcasterNode>(context, base));
  add(std::make_unique<srf_control::DiffDriveControllerNode>(context, base, "diff_drive_controller",  // 바퀴 오도메트리 그대로 (EKF 없음)
      Params{{"wheel_separation", o.wheel_separation}, {"wheel_radius", o.wheel_radius}, {"odom_publish_rate", 50.0}, {"publish_tf", true}}));
  add(std::make_unique<srf_control::ForwardCommandControllerNode>(context, base, "arm_command_controller",
      Params{{"joints", Strings{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}}}));
  add(std::make_unique<opencr_srf::TorqueNode>(context, opencr));
  add(std::make_unique<opencr_srf::EStopNode>(context, opencr));
  add(std::make_unique<srf_tf::RobotStatePublisherNode>(context, "robot_state_publisher", Params{{"robot_description", o.robot_description}}));
  add(std::make_unique<srf_engine::nodes::DiagnosticAggregatorNode>(context));
  if (o.start) add(std::make_unique<StartPoseNode>(context, *o.start));

  // 바퀴 명령: viz 텔레옵 (사람이 직접 — 이긴다) · 리더 → twist_mux → (라이다가 있으면 충돌 멈춤) → cmd_vel
  add(std::make_unique<srf_mux::TwistMuxNode>(
      context, "twist_mux",
      Params{{"cmd_vel_out", std::string(lidar != nullptr ? "cmd_vel_mux" : "cmd_vel")}, {"topics", Strings{"teleop", "leader"}},
             {"teleop.topic", std::string("cmd_vel_teleop")}, {"teleop.priority", std::int64_t{100}}, {"teleop.timeout", 0.5},
             {"leader.topic", std::string("cmd_vel_leader")}, {"leader.priority", std::int64_t{50}}, {"leader.timeout", 0.3}}));
  if (lidar != nullptr) {
    add(std::make_unique<lds03_srf::Lds03Node>(context, *lidar, "lds03", Params{{"topic", std::string("scan")}, {"frame_id", std::string("base_scan")}}));
    // 몸 앞 6 cm 에서 선다 (recycling-ws 와 같은 칸). 감속 칸은 뺐다: 책상 앞에서 팔로워만 느려져 리더와 어긋난다
    add(std::make_unique<srf_nav::CollisionMonitorNode>(
        context, "collision_monitor",
        Params{{"cmd_vel_in_topic", std::string("cmd_vel_mux")}, {"cmd_vel_out_topic", std::string("cmd_vel")}, {"scan.topic", std::string("scan")},
               {"polygons", Strings{"PolygonStop"}}, {"PolygonStop.points", std::vector<double>{0.13, 0.14, 0.13, -0.14, 0.0, -0.14, 0.0, 0.14}},
               {"ignore_collision_during_teleop", true}}));
  }
  if (camera != nullptr) {  // 손목 D435. 끄고 켜기: realsense 노드의 enable_color · enable_depth · pointcloud (실행 중에도)
    auto wrist = std::make_unique<realsense_srf::RealSenseNode>(context, *camera, "realsense", Params{{"pointcloud", true}, {"pointcloud_period", 0.2}, {"mask_shadow", 0.1}});  // recycling-ws 와 같은 값
    if (!o.gripper_mask.empty())  // 그리퍼는 깊이의 최소 거리보다 가까워 점이 없다: 그 뒤의 점에 그리퍼 색이 칠해지지 않게 뺀다
      wrist->set_mask_provider([mask = GripperMask(o.gripper_mask)](const srf_tf::Buffer& tf, double stamp) { return mask.at(tf.lookup_transform("link5", "gripper_left_link", stamp).transform.translation.y - 0.021); });
    add(std::move(wrist));
  }
  if (desk_camera != nullptr) add(std::make_unique<realsense_srf::RealSenseNode>(context, *desk_camera, "desk_realsense", Params{{"camera_name", std::string("desk_camera")}, {"enable_depth", false}}));
  if (leader != nullptr) {
    auto parameters = o.leader_follower;
    parameters.insert({{"wheel_radius", o.wheel_radius}, {"wheel_separation", o.wheel_separation}});
    add(std::make_unique<srf_teleop::LeaderFollowerNode>(context, *leader, "leader_follower", std::move(parameters)));
  }
}

Engine::~Engine() {
  stop();
  while (!nodes_.empty()) nodes_.pop_back();  // 만든 차례의 반대로
}

bool Engine::start() {
  started_ = context_.devices().start();
  return started_;
}

void Engine::stop() {
  if (!started_) return;
  started_ = false;
  context_.devices().stop();
}

}  // namespace physical_ai
