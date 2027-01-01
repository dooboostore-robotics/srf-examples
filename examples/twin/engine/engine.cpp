#include "engine.hpp"

#include <map>
#include <stdexcept>
#include <utility>

#include "lds03_srf/lds_base_hardware.hpp"
#include "lds03_srf/nodes/lds03_node.hpp"
#include "opencr_srf/nodes/e_stop_node.hpp"
#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/opencr_base_hardware.hpp"
#include "realsense_srf/nodes/realsense_node.hpp"
#include "realsense_srf/realsense_base_hardware.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "srf_localization/nodes/ekf_node.hpp"
#include "srf_map/nodes/map_catalog_node.hpp"
#include "srf_map/nodes/map_marker_node.hpp"
#include "srf_map/nodes/map_saver_node.hpp"
#include "srf_map/nodes/map_server_node.hpp"
#include "srf_mux/nodes/twist_mux_node.hpp"
#include "srf_nav/controllers/controller_plugins.hpp"
#include "srf_nav/nodes/behavior_server_node.hpp"
#include "srf_nav/nodes/bt_navigator_node.hpp"
#include "srf_nav/nodes/collision_monitor_node.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"
#include "srf_nav/nodes/velocity_smoother_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"

namespace twin_test {

namespace {
using Params = std::map<std::string, srf_engine::ParamValue>;
using Strings = std::vector<std::string>;

std::vector<bool> ekf_config(std::initializer_list<std::size_t> enabled) {
  std::vector<bool> config(15, false);
  for (const auto index : enabled) config[index] = true;
  return config;
}
}  // namespace

// 이름 · 값은 multi-control-ws 의 엔진과 같다. 다른 것 하나: 속도를 깎고 막는 것 (velocity_smoother · collision_monitor) 은 스스로 가는 속도에만 건다. 사람과 twin 이 모는 속도 (teleop) 까지 깎으면 twin 이 로봇의 한계와 늦음을 못 잰다
Engine::Engine(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, lds03_srf::LdsBaseHardware& lidar, realsense_srf::RealSenseBaseHardware* camera, const EngineOptions& o)
    : context_(context) {
  const auto add = [this](std::unique_ptr<srf_engine::Node> node) { nodes_.push_back(std::move(node)); };
  auto opencr_node = std::make_unique<opencr_srf::OpenCrNode>(context, opencr, "opencr", Params{{"wheel_radius", o.wheel_radius}, {"wheel_separation", o.wheel_separation}, {"imu_topic", std::string("imu")}, {"imu_frame", std::string("imu_link")}});
  auto controller_manager = std::make_unique<srf_control::ControllerManagerNode>(
      context, "controller_manager",
      Params{{"update_rate", 100.0},
             {"controller_plugins", Strings{"joint_state_broadcaster", "diff_drive_controller"}},
             {"joint_state_broadcaster.type", std::string("joint_state_broadcaster/JointStateBroadcaster")},
             {"diff_drive_controller.type", std::string("diff_drive_controller/DiffDriveController")},
             {"diff_drive_controller.wheel_separation", o.wheel_separation},
             {"diff_drive_controller.wheel_radius", o.wheel_radius},
             {"diff_drive_controller.publish_tf", false},  // odom → base_footprint 는 EKF
             {"diff_drive_controller.command_timeout", 0.5},
             {"diff_drive_controller.odom_publish_rate", 50.0}},
      opencr_node->control());
  context_.devices().set_control_hook([manager = controller_manager.get()](double time, double period) { manager->update(time, period); }, 0.01);
  add(std::move(controller_manager));
  add(std::move(opencr_node));
  add(std::make_unique<opencr_srf::EStopNode>(context, opencr));
  add(std::make_unique<srf_localization::EkfNode>(  // 바퀴는 직진 · 회전 속도, IMU 는 회전 속도
      context, "ekf_filter_node",
      Params{{"odom0", std::string("odom")}, {"odom0_config", ekf_config({6, 11})}, {"imu0", std::string("imu")}, {"imu0_config", ekf_config({11})}, {"frequency", 50.0}, {"publish_tf", true}}));
  add(std::make_unique<lds03_srf::Lds03Node>(context, lidar, "lds03", Params{{"topic", std::string("scan")}, {"frame_id", std::string("base_scan")}, {"body_filter", false}}));
  if (camera != nullptr)
    add(std::make_unique<realsense_srf::RealSenseNode>(context, *camera, "realsense", Params{{"color_frame", std::string("camera_rgb_optical_frame")}, {"depth_frame", std::string("camera_rgb_optical_frame")}, {"depth_period", 0.1}, {"pointcloud", true}}));
  if (camera != nullptr)  // 뎁스를 3D 지도 (map_surface) 로 쌓는다: 전역 costmap 과 화면의 "실시간 3D"
    add(std::make_unique<srf_point_cloud_reconstruction::PointCloudReconstructionNode>(context, "point_cloud_reconstruction", Params{{"slam_status_topic", std::string("slam_status")}, {"clear_range_m", 10.0}, {"voxel_size", 0.02}, {"truncation", 0.06}}));
  add(std::make_unique<srf_mux::TwistMuxNode>(  // 웹 · 창의 텔레옵 → cmd_vel. 0.5 초 끊기면 선다
      context, "twist_mux",
      Params{{"cmd_vel_out", std::string("cmd_vel")}, {"topics", Strings{"teleop", "navigation"}}, {"navigation.topic", std::string("cmd_vel_nav_safe")}, {"navigation.priority", std::int64_t{10}}, {"navigation.timeout", 0.3}, {"teleop.topic", std::string("cmd_vel_teleop")}, {"teleop.priority", std::int64_t{100}}, {"teleop.timeout", 0.5}}));
  add(std::make_unique<srf_tf::RobotStatePublisherNode>(context, "robot_state_publisher", Params{{"robot_description", o.robot_description}}));
  add(std::make_unique<srf_engine::nodes::DiagnosticAggregatorNode>(context));
  add(std::make_unique<srf_cartographer::CartographerNode>(context, "cartographer_node", Params{{"mode", std::string("mapping")}, {"scan_topic", std::string("scan")}, {"points_topic", std::string()}}));  // map → odom
  add(std::make_unique<srf_map::MapServerNode>(context, "map_server", Params{{"maps_directory", o.maps_directory}}));
  add(std::make_unique<srf_map::MapSaverNode>(context, "map_saver", Params{{"maps_directory", o.maps_directory}}));
  add(std::make_unique<srf_map::MapCatalogNode>(context, "map_catalog", Params{{"maps_directory", o.maps_directory}}));
  add(std::make_unique<srf_map::MapMarkerNode>(context, "map_marker"));  // 지도에 그린 금지 · 느린 구역
  add_navigation(camera != nullptr);
}

// 목표 (Viz 의 Navigation) → bt_navigator → planner_server (global_costmap) → controller_server (local_costmap) → cmd_vel_nav → velocity_smoother → collision_monitor → cmd_vel_nav_safe → twist_mux
void Engine::add_navigation(bool depth) {
  const auto add = [this](std::unique_ptr<srf_engine::Node> node) { nodes_.push_back(std::move(node)); };
  add(std::make_unique<srf_nav::VelocitySmootherNode>(context_, "velocity_smoother",
      Params{{"cmd_vel_in_topic", std::string("cmd_vel_nav")}, {"cmd_vel_out_topic", std::string("cmd_vel_smoothed")}, {"max_linear_accel", 0.5}, {"max_angular_accel", 2.0}, {"max_linear_speed", 0.26}, {"max_angular_speed", 1.0}, {"frequency", 100.0}, {"input_timeout", 0.5}}));
  add(std::make_unique<srf_nav::CollisionMonitorNode>(context_, "collision_monitor",  // 몸 앞 6 cm 에서 서고 20 cm 에서 줄인다
      Params{{"cmd_vel_in_topic", std::string("cmd_vel_smoothed")}, {"cmd_vel_out_topic", std::string("cmd_vel_nav_safe")}, {"scan.topic", std::string("scan")},
             {"PolygonSlow.slowdown_ratio", 0.6},
             {"PolygonStop.points", std::vector<double>{0.13, 0.14, 0.13, -0.14, 0.0, -0.14, 0.0, 0.14}},
             {"PolygonSlow.points", std::vector<double>{0.27, 0.17, 0.27, -0.17, 0.0, -0.17, 0.0, 0.17}},
             {"slowdown_rotation", false}, {"rotation_escape_ratio", 1.0}}));
  const std::string base = "base_footprint", footprint = "[[0.069, 0.133], [0.069, -0.133], [-0.197, -0.133], [-0.197, 0.133]]";
  // costmap 은 planner · controller 가 참조한다: 먼저 넣어 늦게 지운다. 지도에 없는 물체를 전역이 모르면 다시 계획해도 같은 길이 나온다: 센서 층은 둘 다에.
  // obstacle_layer = 라이다 (제 높이 한 줄, 가려져도 기억한다) · voxel_layer = 뎁스 카메라가 본 것 (라이다보다 낮거나 튀어나온 것): 지역은 지금 보는 것, 전역은 쌓은 3D 지도 (map_surface, 불러온 지도 포함. 고개를 돌려도 기억한다). 2D 길에는 몸 높이 (0.5 m) 까지만, 높이 층은 3 m 까지 10 cm 씩
  const auto with_depth = [depth](Params params, Strings clouds, Strings layers) {
    if (depth) {
      layers.insert(std::find(layers.begin(), layers.end(), "obstacle_layer") + 1, "voxel_layer");
      params.insert({{"point_cloud_sources", std::move(clouds)}, {"camera_points.topic", std::string("camera/depth/color/points")}, {"cloud_min_range", 0.3},
                     {"min_obstacle_height", 0.05}, {"max_obstacle_height", 0.5}, {"z_voxels", std::int64_t{30}}, {"z_resolution", 0.1}});
    }
    params.insert({"plugins", std::move(layers)});
    return params;
  };
  auto& global = static_cast<srf_nav::CostmapNode&>(*nodes_.emplace_back(std::make_unique<srf_nav::CostmapNode>(context_, "global_costmap",
      with_depth(Params{{"global_frame", std::string("map")}, {"robot_base_frame", base}, {"resolution", 0.05}, {"robot_radius", 0.11}, {"footprint", footprint}, {"inflation_radius", 0.25}, {"cost_scaling_factor", 3.0}, {"track_unknown_space", true}},
                 {srf_engine::MAP_SURFACE_TOPIC_NAME}, {"static_layer", "obstacle_layer", "keepout_filter", "inflation_layer", "speed_filter"}))));
  auto& local = static_cast<srf_nav::CostmapNode&>(*nodes_.emplace_back(std::make_unique<srf_nav::CostmapNode>(context_, "local_costmap",
      with_depth(Params{{"global_frame", std::string("odom")}, {"robot_base_frame", base}, {"rolling_window", true}, {"resolution", 0.05}, {"update_frequency", 10.0}, {"robot_radius", 0.11}, {"footprint", footprint}, {"cost_scaling_factor", 1.0},
             {"width", 3.0}, {"height", 3.0}, {"inflation_radius", 0.25}},
                 {"camera_points"}, {"obstacle_layer", "inflation_layer"}))));
  add(std::make_unique<srf_nav::PlannerServerNode>(context_, global, "planner_server",
      Params{{"planner_plugins", Strings{"GridBased", "Theta", "Smac2D", "SmacHybrid"}},
             {"GridBased.plugin", std::string("nav2_navfn_planner::NavfnPlanner")}, {"Theta.plugin", std::string("nav2_theta_star_planner::ThetaStarPlanner")},
             {"Smac2D.plugin", std::string("nav2_smac_planner::SmacPlanner2D")}, {"SmacHybrid.plugin", std::string("nav2_smac_planner::SmacPlannerHybrid")},
             {"SmacHybrid.minimum_turning_radius", 0.2}, {"plan_3d", false}}));
  add(std::make_unique<srf_nav::ControllerServerNode>(context_, local, "controller_server",
      Params{{"controller_plugins", Strings{"FollowPath"}}, {"cmd_vel_topic", std::string("cmd_vel_nav")}, {"controller_frequency", 50.0},
             {"failure_tolerance", 3.0},  // 앞이 막혀 보이면 이만큼은 서서 다시 본다 (recycling-ws 와 같다): 뎁스 카메라가 잘못 찍은 헛점 한 장에 경로를 포기하고 물러났다 (시뮬: 목표 24 개에 2 번)
             {"progress_checker.movement_time_allowance", 60.0}, {"general_goal_checker.xy_goal_tolerance", 0.20}, {"general_goal_checker.yaw_goal_tolerance", 0.35}, {"max_linear_accel", 0.0}, {"max_angular_accel", 0.0},
             {"FollowPath.plugin", std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")},
             {"FollowPath.desired_linear_vel", 0.26}, {"FollowPath.lookahead_dist", 0.35}, {"FollowPath.use_collision_detection", true}, {"FollowPath.allow_reversing", false},
             {"FollowPath.use_rotate_to_heading", true}, {"FollowPath.rotate_to_heading_min_angle", 0.35}, {"FollowPath.rotate_to_heading_angular_vel", 0.6}, {"FollowPath.max_angular_accel", 1.0},
             {"FollowPath.regulated_linear_scaling_min_radius", 0.3}, {"FollowPath.regulated_linear_scaling_min_speed", 0.10}, {"FollowPath.approach_velocity_scaling_dist", 0.3}, {"FollowPath.min_approach_linear_velocity", 0.08}},
      srf_nav::builtin_controllers()));
  add(std::make_unique<srf_nav::BehaviorServerNode>(context_, local, "behavior_server", Params{{"cmd_vel_topic", std::string("cmd_vel_nav")}}));
  add(std::make_unique<srf_nav::BtNavigatorNode>(context_, "bt_navigator", Params{{"robot_base_frame", base}, {"replanning_period", 1.0}, {"number_of_recoveries", std::int64_t{3}}, {"recovery_backup", true}}));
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

}  // namespace twin_test
