#include "engine.hpp"
#include "gripper_mask.hpp"

#include <algorithm>
#include <cstdio>
#include <map>
#include <stdexcept>

#include "android_srf/nodes/sensor_server/sensor_server_node.hpp"
#include "iphone_srf/nodes/sensor_stream/sensor_stream_node.hpp"
#include "lds03_srf/lds_base_hardware.hpp"
#include "lds03_srf/nodes/lds03_node.hpp"
#include "opencr_srf/nodes/e_stop_node.hpp"
#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/opencr_base_hardware.hpp"
#include "picam_srf/nodes/picam_node.hpp"
#include "realsense_srf/nodes/realsense_node.hpp"
#include "realsense_srf/realsense_base_hardware.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_cartographer/nodes/map_merge_node.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "srf_localization/nodes/ekf_node.hpp"
#include "srf_map/codecs.hpp"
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
#include "srf_tf/tf_topics.hpp"

namespace multi_control {

namespace {
using Params = std::map<std::string, srf_engine::ParamValue>;

std::vector<bool> ekf_config(std::initializer_list<int> enabled) {
  std::vector<bool> config(15, false);
  for (const int index : enabled) config[static_cast<std::size_t>(index)] = true;
  return config;
}

// 폰이 붙은 각도: 드라이버는 TF 를 안 낸다 (쓰는 쪽의 몫)
class PhoneMountNode final : public srf_engine::Node {
 public:
  PhoneMountNode(srf_engine::Context& context, const std::array<double, 3>& rpy) : Node(context, "phone_mount"), tf_(*this) {
    srf_engine::msgs::TransformStamped mounted;
    mounted.header.frame_id = "base_footprint";
    mounted.child_frame_id = "phone_link";
    mounted.transform.rotation = srf_engine::math::from_rpy(rpy[0], rpy[1], rpy[2]);
    tf_.send_transform(mounted);
  }

 private:
  srf_tf::StaticTransformBroadcaster tf_;
};
}  // namespace

Engine::Engine(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware* opencr, lds03_srf::LdsBaseHardware* lidar, const EngineOptions& o,
               realsense_srf::RealSenseBaseHardware* camera, picam_srf::PicamBaseHardware* picam)
    : context_(context), opencr_(opencr), lidar_(lidar), camera_(camera) {
  srf_map::register_codecs();  // 지도 서비스를 다른 프로세스 (Viz) 가 부른다
  const auto add = [this](std::unique_ptr<srf_engine::Node> node) { nodes_.push_back(std::move(node)); };

  // 하드웨어 드라이버 노드: 만들면 장치를 켜고 자기 Sensor 와 Control 을 context.devices() 에 붙인다 (실기 · 시뮬 대역 같은 노드)
  if (opencr_ != nullptr) {
    auto opencr_node = std::make_unique<opencr_srf::OpenCrNode>(
        context, *opencr_, "opencr",
        Params{{"wheel_radius", o.wheel_radius}, {"wheel_separation", o.wheel_separation}, {"imu_topic", o.imu_topic}, {"imu_frame", o.imu_frame}});
    // 바퀴: cmd_vel → diff_drive_controller → OpenCR, 엔코더 → odom · joint_states. 팔 컨트롤러는 아직 없다 (팔은 시뮬레이터 패널이 직접 움직인다)
    auto controller_manager = std::make_unique<srf_control::ControllerManagerNode>(
        context, "controller_manager",
        Params{{"update_rate", 100.0},
               {"controller_plugins", std::vector<std::string>{"joint_state_broadcaster", "diff_drive_controller"}},
               {"joint_state_broadcaster.type", std::string("joint_state_broadcaster/JointStateBroadcaster")},
               {"diff_drive_controller.type", std::string("diff_drive_controller/DiffDriveController")},
               {"diff_drive_controller.wheel_separation", o.wheel_separation},
               {"diff_drive_controller.wheel_radius", o.wheel_radius},
               {"diff_drive_controller.left_wheel", std::string("wheel_left_joint")},
               {"diff_drive_controller.right_wheel", std::string("wheel_right_joint")},
               {"diff_drive_controller.cmd_vel_topic", std::string("cmd_vel")},
               {"diff_drive_controller.odom_topic", std::string("odom")},
               {"diff_drive_controller.odom_frame", std::string("odom")},
               {"diff_drive_controller.base_frame", std::string("base_footprint")},
               {"diff_drive_controller.publish_tf", false},
               {"diff_drive_controller.command_timeout", 0.5},
               {"diff_drive_controller.odom_publish_rate", 50.0}},
        opencr_node->control());
    // 컨트롤러는 제어 루프 (DeviceManager: 읽기 → 이 훅 → 쓰기) 안에서 돈다 — recycling-ws 와 같다 (control_period 0.01 s)
    context_.devices().set_control_hook([manager = controller_manager.get()](double time, double period) { manager->update(time, period); }, 0.01);
    add(std::move(controller_manager));
    add(std::move(opencr_node));
    add(std::make_unique<opencr_srf::EStopNode>(context, *opencr_));
    // robot_localization 표준 (recycling-ws 와 같다): 바퀴는 직진 · 회전 속도, IMU 는 회전 속도
    add(std::make_unique<srf_localization::EkfNode>(
        context, "ekf_filter_node",
        Params{{"odom0", std::string("odom")}, {"odom0_config", ekf_config({6, 11})}, {"imu0", o.imu_topic}, {"imu0_config", ekf_config({11})},
               {"frequency", 50.0}, {"publish_tf", true}}));
  }
  if (lidar_ != nullptr) {
    add(std::make_unique<lds03_srf::Lds03Node>(context, *lidar_, "lds03", Params{{"topic", o.scan_topic}, {"frame_id", o.scan_frame}}));
  }
  if (camera_ != nullptr) {
    auto realsense = std::make_unique<realsense_srf::RealSenseNode>(
        context, *camera_, "realsense",
        Params{{"color_topic", o.camera_color_topic}, {"depth_topic", o.camera_depth_topic}, {"color_frame", o.camera_color_frame}, {"depth_frame", o.camera_depth_frame},
               {"depth_period", o.camera_depth_period}, {"pointcloud", true}, {"pointcloud_topic", o.camera_points_topic},
               {"color_hfov_deg", o.camera_color_hfov_deg}, {"depth_hfov_deg", o.camera_depth_hfov_deg}, {"depth_vfov_deg", o.camera_depth_vfov_deg},
               {"mask_shadow", o.gripper_mask.empty() ? 0.0 : 0.1}});  // 그리퍼 옆 스테레오 그림자 (화면 폭 10 %) 도 뺀다 (recycling-ws 와 같다)
    if (!o.gripper_mask.empty()) {  // 자기 그리퍼와 그 뒤의 잘못 잰 점이 로봇 둘레의 장애물이 되지 않게
      realsense->set_mask_provider([mask = GripperMask(o.gripper_mask)](const srf_tf::Buffer& tf, double stamp) {
        return mask.at(tf.lookup_transform("link5", "gripper_left_link", stamp).transform.translation.y - 0.021);  // 관절값 0 의 자리
      });
    }
    add(std::move(realsense));
  }

  if (picam != nullptr) add(std::make_unique<picam_srf::PicamNode>(context, *picam, "picam", o.picam_parameters));
  if (!o.phone.empty()) {
    auto parameters = o.phone_parameters;
    parameters.insert({"imu_frame", std::string("phone_link")});  // imu_link 는 OpenCR 것
    if (o.phone == "iphone") add(std::make_unique<iphone_srf::SensorStreamNode>(context, "sensor_stream", parameters));
    else if (o.phone == "android") add(std::make_unique<android_srf::SensorServerNode>(context, "sensor_server", parameters));
    else throw std::invalid_argument("multi_control::Engine: phone 은 iphone · android 다 (받은 것: " + o.phone + ")");
    add(std::make_unique<PhoneMountNode>(context, o.phone_rpy));
  }

  add(std::make_unique<srf_engine::nodes::DiagnosticAggregatorNode>(context));  // diagnostics → diagnostics_agg (Viz 의 Diagnostics 탭)
  // 조종 (Viz 텔레옵 · 시뮬레이터 창 → cmd_vel_teleop) 과 주행 (controller · behavior → cmd_vel_nav) → twist_mux (텔레옵이 이긴다) → cmd_vel_mux
  //   → velocity_smoother → (2D 라이다가 있으면 collision_monitor →) cmd_vel (로봇) — recycling-ws 와 같은 길 · 우선순위
  const bool collision = lidar_ != nullptr;  // shortcut: collision_monitor 는 LaserScan 만 본다 — 드론 (scan 없음) 은 빼고, 3D 라이다 클라우드를 받게 되면 넣는다
  add(std::make_unique<srf_mux::TwistMuxNode>(
      context, "twist_mux",
      Params{{"cmd_vel_out", std::string("cmd_vel_mux")}, {"topics", std::vector<std::string>{"teleop", "navigation"}},
             {"navigation.topic", std::string("cmd_vel_nav")}, {"navigation.priority", std::int64_t{10}}, {"navigation.timeout", 0.3},
             {"teleop.topic", std::string("cmd_vel_teleop")}, {"teleop.priority", std::int64_t{100}}, {"teleop.timeout", 0.5}}));
  add(std::make_unique<srf_nav::VelocitySmootherNode>(
      context, "velocity_smoother",
      o.flies ? Params{{"cmd_vel_in_topic", std::string("cmd_vel_mux")}, {"cmd_vel_out_topic", std::string("cmd_vel")},  // 드론: 옆 · 위아래도 (텔레옵 그대로 통하게 넉넉히)
                       {"max_linear_accel", 1.0}, {"max_angular_accel", 2.0}, {"max_linear_speed", 1.0}, {"max_angular_speed", 1.5},
                       {"max_linear_speed_y", 1.0}, {"max_linear_speed_z", 0.5}, {"max_linear_accel_z", 1.0}, {"frequency", 100.0}, {"input_timeout", 0.5}}
              : Params{{"cmd_vel_in_topic", std::string("cmd_vel_mux")}, {"cmd_vel_out_topic", std::string(collision ? "cmd_vel_smoothed" : "cmd_vel")},
                       {"max_linear_accel", 0.5}, {"max_angular_accel", 2.0}, {"max_linear_speed", 0.26}, {"max_angular_speed", 1.0},
                       {"frequency", 100.0}, {"input_timeout", 0.5}}));
  if (collision) {  // 터틀봇 몸 (앞 0.069, 폭 ±0.133) 앞 6 cm 에서 서고 20 cm 에서 줄인다 (recycling-ws 와 같다)
    add(std::make_unique<srf_nav::CollisionMonitorNode>(
        context, "collision_monitor",
        Params{{"cmd_vel_in_topic", std::string("cmd_vel_smoothed")}, {"cmd_vel_out_topic", std::string("cmd_vel")}, {"scan.topic", o.scan_topic},
               {"PolygonSlow.slowdown_ratio", 0.6},
               {"PolygonStop.points", std::vector<double>{0.13, 0.14, 0.13, -0.14, 0.0, -0.14, 0.0, 0.14}},
               {"PolygonSlow.points", std::vector<double>{0.27, 0.17, 0.27, -0.17, 0.0, -0.17, 0.0, 0.17}},
               {"slowdown_rotation", false}, {"rotation_escape_ratio", 1.0}, {"ignore_collision_during_teleop", true}}));
  }
  add(std::make_unique<srf_tf::RobotStatePublisherNode>(context, "robot_state_publisher", Params{{"robot_description", o.robot_description}}));
  add(std::make_unique<srf_point_cloud_reconstruction::PointCloudReconstructionNode>(
      context, "point_cloud_reconstruction", Params{{"device", std::string("auto")}, {"cloud_topic", o.camera_points_topic},
                                                     {"slam_status_topic", std::string("slam_status")},
                                                     {"clear_range_m", 10.0}, {"clear_cloud_topic", o.clear_cloud_topic}, {"occluded_clear_m", 0.0}, {"clear_miss_range_m", o.clear_miss_range}, {"clear_miss_min_deg", o.clear_miss_min_deg}, {"clear_miss_max_deg", o.clear_miss_max_deg}, {"clear_miss_ring_deg", o.clear_miss_ring_deg},  // 시뮬 카메라 depth 끝 (10 m) 까지 본 것으로 옮겨진 물체 (열기구) 의 자국을 지운다  // SLAM stop · 새 탐사에 3D 지도도 비운다
                                                     // shortcut: map_surface 는 지도 전체가 메시지 하나 (점마다 16 바이트) 라 4 MiB (srf-engine 의 kMaxFrame, 약 26 만 점) 를 넘으면
                                                     //   연결이 끊긴다 — 1 cm 칸으로는 방 (5 x 4 m) 도 넘는다. 방 2 cm · 마을 5 cm (월드가 정해 넘긴다); 제대로는 표면을 조각 (타일) 으로 내야 한다
                                                     {"voxel_size", o.surface_voxel_size},
                                                     {"truncation", std::max(0.04, 3.0 * o.surface_voxel_size)}}));  // 칸이 크면 표면 띠도 같이 (띠가 칸보다 얇으면 표면이 끊긴다)
  const bool camera_only = lidar_ == nullptr && o.points_topic == srf_engine::POINTS_TOPIC_NAME;  // 3D 라이다 (lidar/points) 는 둘레를 다 본다
  add(std::make_unique<srf_cartographer::CartographerNode>(
      context, "cartographer_node",
      Params{{"mode", std::string("mapping")}, {"scan_topic", lidar_ != nullptr ? o.scan_topic : std::string()}, {"points_topic", o.points_topic},
             {"points_min_height", o.points_min_height}, {"points_max_height", o.points_max_height},
             {"points_exclude_boxes", o.points_exclude_boxes}, {"points_self_filter_padding", o.points_self_filter_padding},
             {"points_min_range", o.points_min_range}, {"points_max_range", o.points_max_range}, {"points_floor_slope", o.points_floor_slope},
             {"map_mesh_memory_mb", 200.0}, {"occluded_clear_m", 0.0}, {"map_surface_resolution", 0.05},  // 지도를 저장할 때 면까지 (surface.ply). 칸 5 cm: 1 분 반 걸은 지도가 PC 코어 하나로 10 s (2 cm 는 40 s) — Pi 는 그 몇 배다
             // 카메라만 (라이다 없음): 시야가 좁아 벽 한 면만 보일 때 매칭이 벽을 따라 미끄러진다 — 예상 자리 (odom) 에서 멀수록 점수를 깎는다.
             //   sim_check --drift (turtlebot-camera, 8 m): 0 → 1.56 m · 10 → 0.09 m · 50 → 0.05 m · 200 → 0.045 m (2.4°) · 1000 → 0.07 m (5.6°, odom 그대로)
             {"matcher.translation_delta_cost_weight", camera_only ? 50.0 : 0.0}, {"matcher.rotation_delta_cost_weight", camera_only ? 50.0 : 0.0}}));
  add(std::make_unique<srf_map::MapServerNode>(context, "map_server", Params{{"maps_directory", o.maps_directory}}));
  add(std::make_unique<srf_map::MapSaverNode>(context, "map_saver", Params{{"maps_directory", o.maps_directory}}));
  add(std::make_unique<srf_map::MapMarkerNode>(context, "map_marker"));  // 지도 마커·구역 (map_catalog 가 지도 폴더의 markers.yaml 을 같이 불러오고 저장, recycling-ws 와 같다)
  add(std::make_unique<srf_map::MapCatalogNode>(
      context, "map_catalog",
      Params{{"maps_directory", o.maps_directory}, {"map_server", std::string("map_server")}, {"map_saver", std::string("map_saver")}, {"list_period", 1.0}}));
  add(std::make_unique<srf_cartographer::MapMergeNode>(context, "map_merge", Params{{"maps_directory", o.maps_directory}}));  // 저장된 지도 여럿 → 새 지도 (Viz 의 지도 합치기). 부를 때만 돈다
  // 주행 (Nav2 짜임, recycling-ws 와 같다): Viz 의 Navigation 탭이 찍은 목표 → bt_navigator (navigate_to_pose) → planner_server (global_costmap)
  //   → controller_server (local_costmap) → cmd_vel_nav. 막히면 behavior_server (spin · backup · wait). SLAM 으로 만드는 지도 (map) 위에서 바로 간다
  //   드론 (o.flies): srf-nav 의 3D 를 켠다 — costmap voxel_layer (map_surface 의 높이 층), 3D planner + keep_altitude (Viz 의 2D 목표는 지금 높이로),
  //   controller 의 고도 (max_vel_z) · RPP (recycling-ws 와 같다). 로봇 자리는 base_link (base_footprint 는 바닥에 내린 자리라 z 가 0 이다)
  const std::string base = o.flies ? "base_link" : "base_footprint";
  // 터틀봇 몸 (base_footprint 기준, recycling-ws 와 같다): 상자 0.266 x 0.266 m 가 중심 x = -0.064 — 앞 0.069 · 뒤 0.197. 드론은 원 (프로펠러 끝 0.16 m + 여유)
  const std::string footprint = o.flies ? "[]" : "[[0.069, 0.133], [0.069, -0.133], [-0.197, -0.133], [-0.197, 0.133]]";
  const double radius = o.flies ? 0.2 : 0.11;
  Params voxels{{"point_cloud_sources", std::vector<std::string>{srf_engine::MAP_SURFACE_TOPIC_NAME}},
                {"min_obstacle_height", o.points_min_height}, {"max_obstacle_height", 10.4}, {"z_voxels", std::int64_t{52}}, {"z_resolution", 0.2}};  // 드론 최대 고도 (10 m) 위까지 20 cm 층 — 3 m 까지만 두면 그 위에서는 "시작이 지도 (높이 층) 밖" 으로 계획이 실패한다
  Params global{{"global_frame", std::string("map")}, {"robot_base_frame", base}, {"resolution", 0.05}, {"robot_radius", radius}, {"footprint", footprint},
                {"inflation_radius", o.flies ? 0.5 : 0.25}, {"cost_scaling_factor", 3.0},
                // 드론의 2D 지도는 클라우드 (points) 만으로 만들어 막힌 칸만 안다 — 모르는 칸을 빈 칸으로 본다
                {"track_unknown_space", !o.flies},
                {"plugins", o.flies ? std::vector<std::string>{"static_layer", "voxel_layer", "keepout_filter", "inflation_layer", "speed_filter"}
                                    : std::vector<std::string>{"static_layer", "obstacle_layer", "voxel_layer", "keepout_filter", "inflation_layer", "speed_filter"}}};
  Params local{{"global_frame", std::string("odom")}, {"robot_base_frame", base}, {"rolling_window", true}, {"resolution", 0.05}, {"update_frequency", 10.0},
               {"robot_radius", radius}, {"footprint", footprint}, {"cost_scaling_factor", 1.0},
               {"width", o.flies ? 3.0 : 1.0}, {"height", o.flies ? 3.0 : 1.0}, {"inflation_radius", o.flies ? 0.3 : 0.1},
               // 바퀴 로봇 (recycling-ws 와 같다): 라이다가 있으면 장애물 층 없이 부풀림만 — 쌓인 3D 지도의 벽을 넣으면 좁은 길 (경기장 주차 칸) 에서
               //   RPP 가 "앞 경로가 벽에 닿는다" 로 거부했다. 장애물은 global costmap (지도) 으로 planner 가 돈다. 카메라만이면 지금 보는 뎁스 구름만
               {"plugins", o.flies || lidar_ == nullptr ? std::vector<std::string>{"voxel_layer", "inflation_layer"} : std::vector<std::string>{"inflation_layer"}}};
  if (o.flies) {
    global.insert(voxels.begin(), voxels.end()), local.insert(voxels.begin(), voxels.end());
  } else {  // 바퀴 로봇의 global: 지도에 없는 물체도 안다 (모르면 다시 계획해도 같은 길이 나온다) — 라이다 (제 높이 한 줄) + 뎁스로 쌓은 3D 지도 (불러온 지도 포함), 2D 길에는 몸 높이 (0.5 m) 까지만, 높이 층은 3 m 까지 10 cm 씩
    global.insert({{"scan.topic", o.scan_topic}, {"point_cloud_sources", std::vector<std::string>{srf_engine::MAP_SURFACE_TOPIC_NAME}},
                   {"min_obstacle_height", o.points_min_height}, {"max_obstacle_height", 0.5}, {"z_voxels", std::int64_t{30}}, {"z_resolution", 0.1}});
  }
  if (!o.flies && lidar_ == nullptr) {  // 카메라만인 바퀴 로봇의 local (recycling-ws 와 같다): 지금 보는 뎁스 구름 — 매 장 바꿔 넣어 지금 보이는 것만 남는다 (2D)
    local.insert({{"point_cloud_sources", std::vector<std::string>{"camera_points"}}, {"camera_points.topic", o.camera_points_topic},
                  {"cloud_min_range", 0.3}, {"min_obstacle_height", 0.05}, {"max_obstacle_height", 0.5}, {"z_voxels", std::int64_t{0}}});
  }
  // costmap 은 planner · controller 가 참조한다 — 먼저 넣어 (~Engine 이 뒤부터 지운다) 늦게 지운다
  auto& global_costmap = static_cast<srf_nav::CostmapNode&>(*nodes_.emplace_back(std::make_unique<srf_nav::CostmapNode>(context, "global_costmap", global)));
  auto& local_costmap = static_cast<srf_nav::CostmapNode&>(*nodes_.emplace_back(std::make_unique<srf_nav::CostmapNode>(context, "local_costmap", local)));
  add(std::make_unique<srf_nav::PlannerServerNode>(
      context, global_costmap, "planner_server",
      Params{{"planner_plugins", std::vector<std::string>{"GridBased", "Theta", "Smac2D", "SmacHybrid"}},
             {"GridBased.plugin", std::string("nav2_navfn_planner::NavfnPlanner")}, {"Theta.plugin", std::string("nav2_theta_star_planner::ThetaStarPlanner")},
             {"Smac2D.plugin", std::string("nav2_smac_planner::SmacPlanner2D")}, {"SmacHybrid.plugin", std::string("nav2_smac_planner::SmacPlannerHybrid")},
             {"SmacHybrid.minimum_turning_radius", 0.2}, {"keep_altitude", o.flies}, {"plan_3d", o.flies}}));  // 바퀴 로봇은 2D 로 찾는다 (recycling-ws 와 같다)
  Params controller{{"controller_plugins", std::vector<std::string>{"FollowPath"}}, {"cmd_vel_topic", std::string("cmd_vel_nav")}, {"controller_frequency", 50.0},
                    {"progress_checker.movement_time_allowance", 60.0}, {"general_goal_checker.xy_goal_tolerance", 0.20},
                    {"general_goal_checker.yaw_goal_tolerance", 0.35}, {"max_linear_accel", 0.0}, {"max_angular_accel", 0.0}};
  // RPP (recycling-ws 와 같은 값): 제자리 회전으로 출발 · 천천히 돈다 (빠른 회전은 localization 을 깬다). 드론도 같다 — 앞을 보고 간다 (옆 이동은 텔레옵만)
  controller.insert({{"FollowPath.plugin", std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")},
                     {"FollowPath.desired_linear_vel", 0.26}, {"FollowPath.lookahead_dist", 0.35}, {"FollowPath.use_collision_detection", true},
                     {"FollowPath.allow_reversing", false}, {"FollowPath.use_rotate_to_heading", true}, {"FollowPath.rotate_to_heading_min_angle", 0.35},
                     {"FollowPath.rotate_to_heading_angular_vel", 0.6}, {"FollowPath.max_angular_accel", 1.0},
                     {"FollowPath.regulated_linear_scaling_min_radius", 0.3}, {"FollowPath.regulated_linear_scaling_min_speed", 0.10},
                     {"FollowPath.approach_velocity_scaling_dist", 0.3}, {"FollowPath.min_approach_linear_velocity", 0.08}});
  if (o.flies) {  // 드론은 더 빠르다 (velocity_smoother 한계 1.0 m/s): 터틀봇 값 0.26 으로는 느리다 — 빠른 만큼 멀리 보고 일찍 줄인다
    controller["FollowPath.desired_linear_vel"] = 0.8, controller["FollowPath.lookahead_dist"] = 0.8, controller["FollowPath.approach_velocity_scaling_dist"] = 0.8;
    controller["FollowPath.rotate_to_heading_angular_vel"] = 1.0, controller["FollowPath.max_angular_accel"] = 2.0;
    controller.insert({{"max_vel_z", 0.5}, {"general_goal_checker.z_goal_tolerance", 0.15}});  // 경로 높이를 linear.z 로 (controller_server 가 낸다)
  }  // 경로 높이를 linear.z 로 (controller_server 가 낸다)
  add(std::make_unique<srf_nav::ControllerServerNode>(context, local_costmap, "controller_server", controller, srf_nav::builtin_controllers()));
  add(std::make_unique<srf_nav::BehaviorServerNode>(context, local_costmap, "behavior_server", Params{{"cmd_vel_topic", std::string("cmd_vel_nav")}}));
  add(std::make_unique<srf_nav::BtNavigatorNode>(
      context, "bt_navigator",
      Params{{"robot_base_frame", base}, {"replanning_period", 1.0}, {"number_of_recoveries", std::int64_t{3}}, {"recovery_backup", true}}));
}

Engine::~Engine() {
  stop();
  while (!nodes_.empty()) nodes_.pop_back();  // 뒤 (나중에 만든 노드) 부터 — planner · controller 가 앞의 costmap 보다 먼저 멈춘다
}

bool Engine::start() {
  if (started_) return false;
  if (!context_.devices().start()) {
    return false;
  }
  started_ = true;
  const auto state = [](const srf_engine::hardware::Hardware* device) { return device == nullptr ? "off" : device->is_connected() ? "yes" : "no"; };
  std::fprintf(stderr, "[multi_control] hardware: opencr=%s lidar=%s camera=%s\n", state(opencr_), state(lidar_), state(camera_));
  return true;
}

void Engine::stop() {
  if (!started_) return;
  context_.devices().stop();
  if (lidar_ != nullptr) lidar_->stop();
  if (camera_ != nullptr) camera_->stop();
  if (opencr_ != nullptr) opencr_->stop();
  started_ = false;
}

}  // namespace multi_control
