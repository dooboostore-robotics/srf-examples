#include "engine/engine.hpp"

#include <cstdint>
#include <initializer_list>
#include <utility>

#include "lds03_srf/lds_base_hardware.hpp"
#include "lds03_srf/nodes/lds03_node.hpp"
#include "opencr_srf/nodes/e_stop_node.hpp"
#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/opencr_base_hardware.hpp"
#include "opencr_srf/opencr_control.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_localization/nodes/ekf_node.hpp"
#include "srf_map/codecs.hpp"
#include "srf_map/nodes/map_catalog_node.hpp"
#include "srf_map/nodes/map_marker_node.hpp"
#include "srf_map/nodes/map_saver_node.hpp"
#include "srf_map/nodes/map_server_node.hpp"
#include "srf_mux/nodes/twist_mux_node.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_nav/controllers/controller_plugins.hpp"
#include "srf_nav/nodes/behavior_server_node.hpp"
#include "srf_nav/nodes/bt_navigator_node.hpp"
#include "srf_nav/nodes/collision_monitor_node.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"
#include "srf_nav/nodes/velocity_smoother_node.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"

namespace snake_formation {

namespace {
using Strings = std::vector<std::string>;

// 터틀봇의 몸 (base_footprint 에서): 상자 0.266 × 0.266 m, 앞 0.069 · 뒤 0.197
constexpr const char* kFootprint = "[[0.069, 0.133], [0.069, -0.133], [-0.197, -0.133], [-0.197, 0.133]]";

std::vector<bool> ekf_config(std::initializer_list<int> used) {
  std::vector<bool> config(15, false);
  for (const int index : used) config[static_cast<std::size_t>(index)] = true;
  return config;
}
}  // namespace

template <class NodeT, class... Args>
NodeT& Engine::add(Args&&... args) {
  auto node = std::make_unique<NodeT>(context_, std::forward<Args>(args)...);
  NodeT& added = *node;
  nodes_.push_back(std::move(node));
  return added;
}

Engine::Engine(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, lds03_srf::LdsBaseHardware& lidar, const EngineOptions& options)
    : context_(context), opencr_(opencr), lidar_(lidar) {
  srf_nav::register_codecs();  // 통제실이 목표 · 속도 한계 · 지도를 네트워크로 준다
  srf_map::register_codecs();
  add_hardware(options);
  add_velocity();
  add_localization(options);
  add_navigation();
  add<srf_engine::nodes::DiagnosticAggregatorNode>();
}

Engine::~Engine() {
  stop();
  while (!nodes_.empty()) nodes_.pop_back();  // 나중에 만든 것부터: planner · controller 가 costmap 보다 먼저 멈춘다
}

void Engine::add_hardware(const EngineOptions& options) {
  auto opencr = std::make_unique<opencr_srf::OpenCrNode>(context_, opencr_, "opencr", Params{{"wheel_radius", options.wheel_radius}, {"wheel_separation", options.wheel_separation}});
  auto& manager = add<srf_control::ControllerManagerNode>(
      "controller_manager",
      Params{{"update_rate", 100.0},
             {"controller_plugins", Strings{"joint_state_broadcaster", "diff_drive_controller"}},
             {"joint_state_broadcaster.type", std::string("joint_state_broadcaster/JointStateBroadcaster")},
             {"diff_drive_controller.type", std::string("diff_drive_controller/DiffDriveController")},
             {"diff_drive_controller.wheel_separation", options.wheel_separation},
             {"diff_drive_controller.wheel_radius", options.wheel_radius},
             {"diff_drive_controller.left_wheel", std::string("wheel_left_joint")},
             {"diff_drive_controller.right_wheel", std::string("wheel_right_joint")},
             {"diff_drive_controller.cmd_vel_topic", std::string("cmd_vel")},
             {"diff_drive_controller.odom_topic", std::string("odom")},
             {"diff_drive_controller.odom_frame", std::string("odom")},
             {"diff_drive_controller.base_frame", std::string("base_footprint")},
             {"diff_drive_controller.publish_tf", false},  // ekf 가 낸다
             {"diff_drive_controller.command_timeout", 0.5},
             {"diff_drive_controller.odom_publish_rate", 50.0}},
      opencr->control());
  context_.devices().set_control_hook([&manager](double time, double period) { manager.update(time, period); }, 0.01);
  nodes_.push_back(std::move(opencr));
  add<opencr_srf::EStopNode>(opencr_);
  add<lds03_srf::Lds03Node>(lidar_, "lds03", Params{{"topic", std::string("scan")}, {"frame_id", std::string("base_scan")}, {"body_filter", false}});
}

void Engine::add_velocity() {
  add<srf_mux::TwistMuxNode>("twist_mux",
                             Params{{"cmd_vel_out", std::string("cmd_vel_mux")},
                                    {"topics", Strings{"teleop", "navigation"}},
                                    {"navigation.topic", std::string("cmd_vel_nav")},
                                    {"navigation.priority", std::int64_t{10}},
                                    {"navigation.timeout", 0.3},
                                    {"teleop.topic", std::string("cmd_vel_teleop")},
                                    {"teleop.priority", std::int64_t{100}},
                                    {"teleop.timeout", 0.5}});
  add<srf_nav::VelocitySmootherNode>("velocity_smoother",
                                     Params{{"cmd_vel_in_topic", std::string("cmd_vel_mux")},
                                            {"cmd_vel_out_topic", std::string("cmd_vel_smoothed")},
                                            {"max_linear_accel", 0.5},
                                            {"max_angular_accel", 2.0},
                                            {"max_linear_speed", 0.26},
                                            {"max_angular_speed", 1.0},
                                            {"frequency", 100.0},
                                            {"input_timeout", 0.5}});
  add<srf_nav::CollisionMonitorNode>("collision_monitor",  // 몸 앞 6 cm 에서 서고 20 cm 에서 줄인다
                                     Params{{"cmd_vel_in_topic", std::string("cmd_vel_smoothed")},
                                            {"cmd_vel_out_topic", std::string("cmd_vel")},
                                            {"scan.topic", std::string("scan")},
                                            {"PolygonStop.points", std::vector<double>{0.13, 0.14, 0.13, -0.14, 0.0, -0.14, 0.0, 0.14}},
                                            {"PolygonSlow.points", std::vector<double>{0.27, 0.17, 0.27, -0.17, 0.0, -0.17, 0.0, 0.17}},
                                            {"PolygonSlow.slowdown_ratio", 0.6},
                                            {"slowdown_rotation", false},
                                            {"rotation_escape_ratio", 1.0},
                                            {"ignore_collision_during_teleop", true}});
}

void Engine::add_localization(const EngineOptions& options) {
  add<srf_tf::RobotStatePublisherNode>("robot_state_publisher", Params{{"robot_description", options.robot_description}});
  add<srf_localization::EkfNode>("ekf_filter_node",  // 바퀴: 직진 · 회전 속도, IMU: 회전 속도
                                 Params{{"odom0", std::string("odom")}, {"odom0_config", ekf_config({6, 11})}, {"imu0", std::string("imu")}, {"imu0_config", ekf_config({11})}, {"frequency", 50.0}, {"publish_tf", true}});
  add<srf_cartographer::CartographerNode>("cartographer_node", Params{{"mode", std::string("mapping")}, {"scan_topic", std::string("scan")}, {"points_topic", std::string()}});  // 지도를 받으면 그 지도에서 자리를 찾는다
  add<srf_map::MapServerNode>("map_server", Params{{"maps_directory", options.maps_directory}});
  add<srf_map::MapSaverNode>("map_saver", Params{{"maps_directory", options.maps_directory}});
  add<srf_map::MapMarkerNode>("map_marker");
  add<srf_map::MapCatalogNode>("map_catalog",  // 통제실이 여기로 모두의 지도를 보낸다
                               Params{{"maps_directory", options.maps_directory}, {"map_server", std::string("map_server")}, {"map_saver", std::string("map_saver")}, {"list_period", 1.0}});
}

void Engine::add_navigation() {
  const std::string base = "base_footprint", footprint = kFootprint;
  auto& global = add<srf_nav::CostmapNode>("global_costmap",
                                           Params{{"global_frame", std::string("map")},
                                                  {"robot_base_frame", base},
                                                  {"resolution", 0.05},
                                                  {"footprint", footprint},
                                                  {"track_unknown_space", true},
                                                  {"plugins", Strings{"static_layer", "obstacle_layer", "keepout_filter", "inflation_layer"}},
                                                  {"scan.topic", std::string("scan")},
                                                  {"inflation_radius", 0.45},  // m: 선두가 돌아 나올 때 다른 로봇을 멀찍이 비켜 간다
                                                  {"cost_scaling_factor", 3.0}});
  auto& local = add<srf_nav::CostmapNode>("local_costmap",  // 의자 · 책상 · 다른 로봇: 지도에 없는 것
                                          Params{{"global_frame", std::string("odom")},
                                                 {"robot_base_frame", base},
                                                 {"rolling_window", true},
                                                 {"resolution", 0.05},
                                                 {"update_frequency", 10.0},
                                                 {"footprint", footprint},
                                                 {"width", 2.0},
                                                 {"height", 2.0},
                                                 {"plugins", Strings{"obstacle_layer", "inflation_layer"}},
                                                 {"scan.topic", std::string("scan")},
                                                 {"inflation_radius", 0.1},
                                                 {"cost_scaling_factor", 1.0}});
  add<srf_nav::PlannerServerNode>(global, "planner_server", Params{{"planner_plugins", Strings{"GridBased"}}, {"GridBased.plugin", std::string("nav2_navfn_planner::NavfnPlanner")}});
  add<srf_nav::ControllerServerNode>(local, "controller_server",
                                     Params{{"controller_plugins", Strings{"FollowPath"}},
                                            {"cmd_vel_topic", std::string("cmd_vel_nav")},
                                            {"controller_frequency", 50.0},
                                            {"progress_checker.movement_time_allowance", 60.0},
                                            {"general_goal_checker.xy_goal_tolerance", 0.05},  // m: 앞 로봇에 바짝 붙고, 충전소에 정확히 선다
                                            {"general_goal_checker.yaw_goal_tolerance", 0.35},
                                            {"goal_slowdown_dist", 0.15},  // m: 목표가 계속 새로 오니 끝에서 일찍 느려지지 않게
                                            {"FollowPath.plugin", std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")},
                                            {"FollowPath.desired_linear_vel", 0.26},
                                            {"FollowPath.lookahead_dist", 0.35},
                                            {"FollowPath.goal_dist_tol", 0.05},  // xy_goal_tolerance 와 같게: 더 크면 닿기 전에 마지막 방향으로 돌아서 도착하지 못한다
                                            {"FollowPath.use_collision_detection", true},
                                            {"FollowPath.allow_reversing", false},
                                            {"FollowPath.use_rotate_to_heading", true},
                                            {"FollowPath.rotate_to_heading_min_angle", 0.35},
                                            {"FollowPath.rotate_to_heading_angular_vel", 0.6},  // rad/s: 빨리 돌면 위치추정이 깨진다
                                            {"FollowPath.max_angular_accel", 1.0},
                                            {"FollowPath.regulated_linear_scaling_min_radius", 0.3},
                                            {"FollowPath.regulated_linear_scaling_min_speed", 0.10},
                                            {"FollowPath.approach_velocity_scaling_dist", 0.15},
                                            {"FollowPath.min_approach_linear_velocity", 0.08}},
                                     srf_nav::builtin_controllers());
  add<srf_nav::BehaviorServerNode>(local, "behavior_server", Params{{"cmd_vel_topic", std::string("cmd_vel_nav")}, {"max_ang", 0.6}});  // rad/s: 빨리 돌면 위치추정이 깨진다
  add<srf_nav::BtNavigatorNode>("bt_navigator",  // 다른 로봇 사이에서 돌고 물러나 봐야 소용없다: 한 번만 해 보고 막혔다고 알린다
                                Params{{"robot_base_frame", base}, {"replanning_period", 1.0}, {"number_of_recoveries", std::int64_t{1}}, {"recovery_backup", true}});
}

bool Engine::start() {
  if (!started_) started_ = context_.devices().start();
  return started_;
}

void Engine::stop() {
  if (!started_) return;
  started_ = false;
  context_.devices().stop();
  lidar_.stop();
  opencr_.stop();
}

}  // namespace snake_formation
