#include "engine/engine.hpp"

#include <algorithm>
#include <map>
#include <stdexcept>
#include <utility>

#include "engine/nodes/legs/legs_node.hpp"
#include "engine/nodes/pick/pick_node.hpp"
#include "engine/nodes/poses/poses_node.hpp"
#include "engine/walk/walk_controller.hpp"
#include "lds03_srf/lds_base_hardware.hpp"
#include "lds03_srf/nodes/lds03_node.hpp"
#include "opencr_srf/nodes/e_stop_node.hpp"
#include "realsense_srf/nodes/realsense_node.hpp"
#include "realsense_srf/realsense_base_hardware.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_control/controllers/joint_state_broadcaster.hpp"
#include "srf_control/controllers/joint_trajectory_controller.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_localization/nodes/ekf_node.hpp"
#include "srf_manipulation/nodes/move_group_node.hpp"
#include "srf_manipulation/nodes/moveit_executor_node.hpp"
#include "srf_manipulation/nodes/moveit_planner_node.hpp"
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
#include "srf_nav/nodes/frontier_explorer_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"

namespace chameleon {

namespace {
using Params = std::map<std::string, srf_engine::ParamValue>;
using Strings = std::vector<std::string>;
constexpr double kCycle = 0.01;  // s, of the control loop

std::vector<bool> ekf_config(std::initializer_list<std::size_t> enabled) {
  std::vector<bool> config(15, false);
  for (const auto index : enabled) config[index] = true;
  return config;
}
}  // namespace

Engine::Engine(srf_engine::Context& context, LegBoard& front, LegBoard& rear, lds03_srf::LdsBaseHardware& lidar, realsense_srf::RealSenseBaseHardware* camera, const EngineOptions& o)
    : context_(context), urdf_(srf_engine::parse_urdf(o.robot_description)), legs_(front, rear, urdf_) {
  const auto add = [this](std::unique_ptr<srf_engine::Node> node) { nodes_.push_back(std::move(node)); };
  // Legs: the two boards, and the controller that turns cmd_vel into steps
  auto legs = std::make_unique<LegsNode>(context, legs_);
  const std::array<Leg, 4> shapes{Leg(urdf_, kLegs[0]), Leg(urdf_, kLegs[1]), Leg(urdf_, kLegs[2]), Leg(urdf_, kLegs[3])};
  srf_control::ControllerRegistry types;  // only these: what writes to the motors without looking at the E-STOP cannot be loaded by name
  types.add("joint_state_broadcaster/JointStateBroadcaster", [] { return std::make_unique<srf_control::JointStateBroadcaster>(); });
  double mass = 0.0;
  for (const auto& link : urdf_.links) mass += link.mass;
  types.add("joint_trajectory_controller/JointTrajectoryController", [] { return std::make_unique<srf_control::JointTrajectoryController>(); });  // says to the walk controller (command_topic), not to the motors
  types.add("chameleon/WalkController", [this, shapes, mass, camera] {
    return std::make_unique<WalkController>(legs_, shapes, mass * 9.81, [this, sees = camera != nullptr](bool tilted) {  // the map does not know about the tilt: nothing into it until it is level again
      context_.parameters().set("lds03", "enable_scan", srf_engine::ParamValue{!tilted});
      if (sees) context_.parameters().set("point_cloud_reconstruction", "integrate_period", srf_engine::ParamValue{tilted ? 1e9 : 0.2});  // s. The camera goes on: the pick node looks through it while the body nods
    });
  });
  Params control{{"update_rate", 1.0 / kCycle},
             {"controller_plugins", Strings{"joint_state_broadcaster", "walk_controller", "FL_trajectory_controller", "FR_trajectory_controller"}},
             {"joint_state_broadcaster.type", std::string("joint_state_broadcaster/JointStateBroadcaster")},
             {"walk_controller.type", std::string("chameleon/WalkController")},
             {"walk_controller.stand_at_start", o.stand_at_start}};
  for (const std::string leg : {"FL", "FR"})
    control.insert({{leg + "_trajectory_controller.type", std::string("joint_trajectory_controller/JointTrajectoryController")},
                    {leg + "_trajectory_controller.joints", Strings{leg + "_joint1", leg + "_joint2", leg + "_joint3", leg + "_joint4", leg + "_gripper_left_joint"}},
                    {leg + "_trajectory_controller.goal_time_tolerance", 0.5}, {leg + "_trajectory_controller.command_topic", std::string("arm_joint_command")}});
  auto controllers = std::make_unique<srf_control::ControllerManagerNode>(context, "controller_manager", std::move(control),
      legs->control(), std::move(types));
  context_.devices().set_control_hook([manager = controllers.get()](double time, double period) { manager->update(time, period); }, kCycle);
  add(std::move(legs));
  add(std::move(controllers));
  add(std::make_unique<opencr_srf::EStopNode>(context, legs_));
  add(std::make_unique<srf_localization::EkfNode>(context, "ekf_filter_node",  // steps: height, forward, sideways and turning speed, IMU: turning speed
      Params{{"odom0", std::string("odom")}, {"odom0_config", ekf_config({2, 6, 7, 11})}, {"imu0", std::string("imu")}, {"imu0_config", ekf_config({11})}, {"two_d_mode", false}, {"frequency", 50.0}, {"publish_tf", true}}));
  add(std::make_unique<srf_mux::TwistMuxNode>(context, "twist_mux",
      Params{{"cmd_vel_out", std::string("cmd_vel")}, {"topics", Strings{"teleop", "pick", "show", "navigation"}}, {"show.topic", std::string("cmd_vel_show")}, {"show.priority", std::int64_t{30}}, {"show.timeout", 0.3}, {"pick.topic", std::string("cmd_vel_pick")}, {"pick.priority", std::int64_t{50}}, {"pick.timeout", 0.3}, {"navigation.topic", std::string("cmd_vel_nav_safe")}, {"navigation.priority", std::int64_t{10}}, {"navigation.timeout", 0.3}, {"teleop.topic", std::string("cmd_vel_teleop")}, {"teleop.priority", std::int64_t{100}}, {"teleop.timeout", 0.5}}));

  // Lidar, body frames, map. The lidar sees the legs and the basket: they are left out where TF says they are
  add(std::make_unique<lds03_srf::Lds03Node>(context, lidar, "lds03", Params{{"topic", std::string("scan")}, {"frame_id", std::string("base_scan")}, {"scan_filter.tf", true}}));
  if (camera != nullptr) {  // what it sees becomes the 3D map (map_surface), without the chameleon's own legs: they are taken out at the place where TF says they are
    add(std::make_unique<realsense_srf::RealSenseNode>(context, *camera, "realsense", Params{{"depth_period", 0.1}, {"pointcloud", true}, {"pointcloud_period", 0.2}}));
    add(std::make_unique<srf_point_cloud_reconstruction::PointCloudReconstructionNode>(context, "point_cloud_reconstruction", Params{{"slam_status_topic", std::string("slam_status")}, {"clear_range_m", 10.0}, {"voxel_size", 0.02}, {"truncation", 0.06}}));
  }
  add(std::make_unique<srf_tf::RobotStatePublisherNode>(context, "robot_state_publisher", Params{{"robot_description", o.robot_description}}));
  add(std::make_unique<srf_cartographer::CartographerNode>(context, "cartographer_node", Params{{"mode", std::string("mapping")}, {"scan_topic", std::string("scan")}, {"points_topic", std::string()}}));
  add(std::make_unique<srf_map::MapServerNode>(context, "map_server", Params{{"maps_directory", o.maps_directory}}));
  add(std::make_unique<srf_map::MapSaverNode>(context, "map_saver", Params{{"maps_directory", o.maps_directory}}));
  add(std::make_unique<srf_map::MapCatalogNode>(context, "map_catalog", Params{{"maps_directory", o.maps_directory}}));
  add(std::make_unique<srf_map::MapMarkerNode>(context, "map_marker"));  // no-go and slow zones drawn on the map
  add_navigation(camera != nullptr);
  add_arm("FL"), add_arm("FR");
  add(std::make_unique<PosesNode>(context));
  if (camera != nullptr) add(std::make_unique<PickNode>(context));
  add(std::make_unique<srf_engine::nodes::DiagnosticAggregatorNode>(context));
}

// The front legs as arms, a chain for each: <leg>_move_group → <leg>_moveit_planner, <leg>_moveit_executor → <leg>_trajectory_controller → arm_joint_command → the walk controller, which lets it through while that leg is the arm
void Engine::add_arm(const std::string& leg) {
  const auto add = [this](std::unique_ptr<srf_engine::Node> node) { nodes_.push_back(std::move(node)); };
  const Strings joints{leg + "_joint1", leg + "_joint2", leg + "_joint3", leg + "_joint4"};
  const Params arm{{"base_link", std::string("base_link")}, {"tip_link", leg + "_end_effector_link"}, {"joint_names", joints},
                   {"gripper_joint", leg + "_gripper_left_joint"}, {"gripper_limits", std::vector<double>{-0.010, 0.019}}, {"min_tcp_z", -0.10}};
  auto planner = arm;
  planner.insert({{"planner.plugin", std::string("srf_moveit/JointSpacePlanner")}, {"max_joint_speed", 0.8}, {"max_joint_accel", 2.0}});
  add(std::make_unique<srf_manipulation::MoveItPlannerNode>(context_, leg + "_moveit_planner", std::move(planner)));
  add(std::make_unique<srf_manipulation::MoveItExecutorNode>(context_, leg + "_moveit_executor", Params{{"joint_names", joints}, {"controller_manager.trajectory_controller", leg + "_trajectory_controller"}, {"controller_manager.action", leg + "_trajectory_controller/follow_joint_trajectory"}, {"controller_manager.manual_controller", std::string()}}));
  add(std::make_unique<srf_manipulation::MoveGroupNode>(context_, leg + "_move_group", arm));
}

std::vector<srf_engine::Remapping> Engine::remappings() {
  std::vector<srf_engine::Remapping> out;
  for (const std::string leg : {"FL", "FR"})
    for (const std::string node : {"_move_group", "_moveit_planner", "_moveit_executor"})
      for (const std::string name : {srf_manipulation::MOVE_ACTION, srf_manipulation::PLAN_ACTION, srf_manipulation::EXECUTE_ACTION, srf_manipulation::PLANNER_QUERY_SERVICE, "moveit/planner_list", "moveit/controller_list", "moveit_status", "moveit_state", "moveit_arm", "moveit_path", "moveit_target_pose"})
        out.push_back({name, leg + "/" + name, leg + node});
  return out;
}

// Goal → bt_navigator → planner_server (global_costmap) → controller_server (local_costmap) → cmd_vel_nav → collision_monitor → cmd_vel_nav_safe → twist_mux → cmd_vel → the walk controller
// Names and values as in the other examples; its own are the size of the body and the pace: 4 or 10 cm/s. The walk controller limits the speed and its changes, so no velocity smoother
void Engine::add_navigation(bool camera) {
  const auto add = [this](std::unique_ptr<srf_engine::Node> node) { nodes_.push_back(std::move(node)); };
  const std::string base = "base_footprint", footprint = "[[0.285, 0.21], [0.285, -0.21], [-0.285, -0.21], [-0.285, 0.21]]";  // it walks with the feet ahead and behind
  auto fastest = kPairs;
  fastest.step_length = 0.08;  // with longer ones it is no faster
  const double speed = Gait::top_speed(fastest);  // the walk controller makes it less: one foot at a time, or as the person wants it
  add(std::make_unique<srf_nav::CollisionMonitorNode>(context_, "collision_monitor",
      Params{{"cmd_vel_in_topic", std::string("cmd_vel_nav")}, {"cmd_vel_out_topic", std::string("cmd_vel_nav_safe")}, {"scan.topic", std::string("scan")}, {"polygons", Strings{"PolygonStop"}},
             {"PolygonStop.points", std::vector<double>{0.34, 0.20, 0.34, -0.20, 0.0, -0.20, 0.0, 0.20}}, {"rotation_escape_ratio", 1.0}}));
  // What is lower or sticks out further than the lidar sees at its one height (15 cm): from the 3D map, up to the height of the body
  const auto with_camera = [camera](Params params, Strings layers) {
    if (camera) {
      layers.insert(std::find(layers.begin(), layers.end(), "obstacle_layer") + 1, "voxel_layer");
      params.insert({{"point_cloud_sources", Strings{srf_engine::MAP_SURFACE_TOPIC_NAME}}, {"min_obstacle_height", 0.05}, {"max_obstacle_height", 0.40}, {"z_voxels", std::int64_t{0}}});
    }
    params.insert({"plugins", std::move(layers)});
    return params;
  };
  // The costmaps are used by the planner and the controller: made first, gone last
  auto& global = static_cast<srf_nav::CostmapNode&>(*nodes_.emplace_back(std::make_unique<srf_nav::CostmapNode>(context_, "global_costmap",
      with_camera(Params{{"global_frame", std::string("map")}, {"robot_base_frame", base}, {"resolution", 0.05}, {"robot_radius", 0.24}, {"footprint", footprint}, {"inflation_radius", 0.50}, {"cost_scaling_factor", 3.0}, {"track_unknown_space", true}},
                  {"static_layer", "obstacle_layer", "keepout_filter", "inflation_layer", "speed_filter"}))));
  auto& local = static_cast<srf_nav::CostmapNode&>(*nodes_.emplace_back(std::make_unique<srf_nav::CostmapNode>(context_, "local_costmap",
      with_camera(Params{{"global_frame", std::string("odom")}, {"robot_base_frame", base}, {"rolling_window", true}, {"resolution", 0.05}, {"update_frequency", 5.0}, {"robot_radius", 0.24}, {"footprint", footprint}, {"inflation_radius", 0.50}, {"cost_scaling_factor", 3.0},
             {"width", 3.0}, {"height", 3.0}}, {"obstacle_layer", "inflation_layer"}))));
  add(std::make_unique<srf_nav::PlannerServerNode>(context_, global, "planner_server",
      Params{{"planner_plugins", Strings{"GridBased"}}, {"GridBased.plugin", std::string("nav2_navfn_planner::NavfnPlanner")}, {"plan_3d", false}}));
  add(std::make_unique<srf_nav::ControllerServerNode>(context_, local, "controller_server",
      Params{{"controller_plugins", Strings{"FollowPath"}}, {"cmd_vel_topic", std::string("cmd_vel_nav")}, {"controller_frequency", 20.0}, {"failure_tolerance", 3.0}, {"goal_slowdown_dist", 0.0},
             {"progress_checker.required_movement_radius", 0.2}, {"progress_checker.movement_time_allowance", 60.0}, {"general_goal_checker.xy_goal_tolerance", 0.10}, {"general_goal_checker.yaw_goal_tolerance", 0.15},
             {"FollowPath.plugin", std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")},
             {"FollowPath.desired_linear_vel", speed}, {"FollowPath.min_approach_linear_velocity", speed}, {"FollowPath.regulated_linear_scaling_min_speed", speed}, {"FollowPath.lookahead_dist", 0.35}, {"FollowPath.goal_dist_tol", 0.10},
             {"FollowPath.use_rotate_to_heading", true}, {"FollowPath.rotate_to_heading_min_angle", 0.35}, {"FollowPath.rotate_to_heading_angular_vel", 0.35}}, srf_nav::builtin_controllers()));
  add(std::make_unique<srf_nav::BehaviorServerNode>(context_, local, "behavior_server", Params{{"cmd_vel_topic", std::string("cmd_vel_nav")}}));
  add(std::make_unique<srf_nav::BtNavigatorNode>(context_, "bt_navigator", Params{{"robot_base_frame", base}, {"replanning_period", 1.0}, {"number_of_recoveries", std::int64_t{3}}, {"recovery_backup", true}}));
  add(std::make_unique<srf_nav::FrontierExplorerNode>(context_, "explore", Params{{"robot_base_frame", base}, {"goal_timeout", 300.0}}));  // "Make the map by itself" in the SLAM tab. 300 s: it walks 4 cm/s
}

Engine::~Engine() {
  stop();
  while (!nodes_.empty()) nodes_.pop_back();  // the last one made goes first: the controllers before the legs
}

void Engine::start() {
  if (!context_.devices().start()) throw std::runtime_error("the control loop did not start");
  started_ = true;
}

void Engine::stop() {
  if (!started_) return;
  started_ = false;
  context_.devices().stop();
}

}  // namespace chameleon
