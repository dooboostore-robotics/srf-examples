#include "engine.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/util/env.hpp"
#include "nodes/artifacts.hpp"
#include "robot_body.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/esdf_node.hpp"
#include "srf_cartographer/nodes/map_merge_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_nav/nodes/collision_monitor_node.hpp"
#include "srf_localization/nodes/ekf_node.hpp"
#include "srf_map/nodes/map_catalog_node.hpp"
#include "srf_map/nodes/map_saver_node.hpp"
#include "srf_nav/nodes/frontier_explorer_node.hpp"
#include "srf_map/nodes/map_marker_node.hpp"
#include "srf_map/nodes/map_server_node.hpp"
#include "srf_manipulation/nodes/move_group_node.hpp"
#include "srf_manipulation/nodes/moveit_executor_node.hpp"
#include "srf_manipulation/nodes/moveit_planner_node.hpp"
#include "srf_nav/nodes/behavior_server_node.hpp"
#include "srf_nav/nodes/bt_navigator_node.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_mux/nodes/twist_mux_node.hpp"
#include "srf_mux/nodes/joint_state_mux_node.hpp"
#include "srf_manipulation/nodes/arm_servo_node.hpp"
#include "srf_nav/nodes/velocity_smoother_node.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "srf_engine/urdf.hpp"

#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/nodes/e_stop_node.hpp"
#include "opencr_srf/nodes/opencr_node.hpp"
#include "lds03_srf/lds_base_hardware.hpp"
#include "opencr_srf/opencr_base_hardware.hpp"
#include "cartographer_parameters.hpp"
#include "nodes/status/robot_status_node.hpp"
#include "nodes/mission/mission_manager_node.hpp"
#include "nodes/camera/detect_ignore.hpp"
#include "nodes/camera/gripper_mask.hpp"
#include "realsense_srf/nodes/depth_processor_node.hpp"
#include "nodes/nav/nav_cell_planner_node.hpp"
#include "nodes/vla/vla_pilot_node.hpp"
#include "srf_system_agent/nodes/system_agent_node.hpp"
#include "lds03_srf/nodes/lds03_node.hpp"
#include "realsense_srf/nodes/realsense_node.hpp"

#include "realsense_srf/realsense_base_hardware.hpp"

namespace rl_recycling {

namespace {

std::string read_text(const std::string& path) {
  std::ifstream stream(path);
  if (!stream) {
    return {};
  }
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

std::vector<bool> ekf_config(std::initializer_list<int> enabled) {
  std::vector<bool> config(15, false);
  for (const int index : enabled) {
    if (index >= 0 && index < 15) {
      config[static_cast<std::size_t>(index)] = true;
    }
  }
  return config;
}

}  // namespace

Engine::Engine(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, lds03_srf::LdsBaseHardware* lidar,
               EngineOptions options, realsense_srf::RealSenseBaseHardware* camera)
    : context_(context), opencr_(opencr), lidar_(lidar), camera_(camera),
      options_(std::move(options)), urdf_(read_text(options_.urdf_path)) {
  if (urdf_.empty()) {
    throw std::runtime_error("Engine: URDF를 읽지 못했다: " + options_.urdf_path);
  }
  robot_footprint_ = robot_footprint(context_, options_.urdf_path);
  // SLAM 이 쓰는 센서 (사용자 2026-12-17): RL_RECYCLING_SLAM_SENSORS = camera (기본 — 지금 시험 중) | lidar | lidar+camera
  //   camera: 라이다를 안 쓴다 — Lds03Node (scan) · collision_monitor (scan 만 본다) 가 안 뜬다.  lidar: 예전 그대로 (재구성 노드 없음)
  //   지도는 만든 센서 조합으로 다시 만든다 (지도에 없는 점은 매칭 점수를 깎는다)
  const std::string slam_sensors = srf_engine::env::get("RL_RECYCLING_SLAM_SENSORS", "camera");
  if (slam_sensors != "camera" && slam_sensors != "lidar" && slam_sensors != "lidar+camera") {
    throw std::invalid_argument("Engine: RL_RECYCLING_SLAM_SENSORS 는 camera | lidar | lidar+camera — 받은 값: " + slam_sensors);
  }
  if (slam_sensors == "camera") lidar_ = nullptr;
  if (lidar_ == nullptr) options_.enable_collision_monitor = false;
  slam_camera_ = camera_ != nullptr && (slam_sensors != "lidar" || lidar_ == nullptr);  // 라이다가 없으면 (--no-lidar) 카메라로

  // 하드웨어 드라이버 노드: 만들면 장치를 켜고 자기 Sensor · Control 을 context 의 매니저에 붙인다 (실기 · 시뮬 대역 같은 노드)
  opencr_node_ = std::make_unique<opencr_srf::OpenCrNode>(
      context_, opencr_, "opencr",
      std::map<std::string, srf_engine::ParamValue>{{"wheel_radius", options_.wheel_radius},
                                             {"wheel_separation", options_.wheel_separation},
                                             {"control_read_period", options_.control_read_period},
                                             {"control_write_period", options_.control_write_period},
                                             {"imu_topic", options_.imu_topic},
                                             {"imu_frame", options_.imu_frame},
                                             {"imu_period", options_.imu_period}});
  e_stop_ = std::make_unique<opencr_srf::EStopNode>(context_, opencr_);
  if (lidar_ != nullptr) {
    lds_node_ = std::make_unique<lds03_srf::Lds03Node>(
        context_, *lidar_, "lds03",
        std::map<std::string, srf_engine::ParamValue>{{"topic", options_.scan_topic},
                                               {"frame_id", options_.scan_frame},
                                               {"period", options_.scan_period},
                                               // 제 몸이 찍힌 점만 거른다. 자리 · 모양은 로봇 모델에서: 손으로 적은 값 (자리 0.060, 옆 ±0.17) 은 모델 (-0.024, ±0.153) 과 달라
                                               //   몸 옆 2 cm · 뒤 10 cm 의 상자까지 지웠고, costmap 이 그 광선을 빈 것으로 보고 상자를 잊어 닿았다 (2026-12-24)
                                               {"body_filter", true},
                                               {"body_box", body_box(robot_footprint_, 0.01)},
                                               {"mount_x", link_poses(srf_engine::parse_urdf(urdf_), {}).at(options_.scan_frame).translation.x}});
  }
  if (camera_ != nullptr && options_.enable_camera) {
    realsense_node_ = std::make_unique<realsense_srf::RealSenseNode>(
        context_, *camera_, "realsense",
        std::map<std::string, srf_engine::ParamValue>{{"color_topic", options_.camera_color_topic},
                                               {"depth_topic", options_.camera_depth_topic},
                                               {"color_frame", options_.camera_color_frame},
                                               {"depth_frame", options_.camera_depth_frame},
                                               {"period", options_.camera_period},
                                               {"depth_period", options_.camera_depth_period},
                                               // 컬러 포인트 클라우드 camera/depth/color/points (ROS realsense2_camera 와 같은 이름). 실행 중에 파라미터로 끌 수 있다
                                               {"pointcloud", true},
                                               // 5 Hz (한 장 6.8 만 점 · 1.1 MB 그대로): 30 Hz 면 와이파이로 33 MB/s — PC (cartographer · viz) 까지 반은 버려지고 늦었다 (실기 2026-12-18)
                                               {"pointcloud_period", 0.2},
                                               // 그리퍼 왼쪽의 스테레오 그림자 (화면 폭 10 %) 도 가린다: 0.8 m 로 잘못 잰 띠가 앞 0.6 m · 높이 15 cm 장애물로 찍혔다 (실기 2026-12-18)
                                               {"mask_shadow", 0.1},
                                               {"color_hfov_deg", options_.camera_color_hfov_deg},
                                               {"depth_hfov_deg", options_.camera_depth_hfov_deg},
                                               {"depth_vfov_deg", options_.camera_depth_vfov_deg}});
  }
  if (options_.enable_status) {
    status_ = std::make_unique<RobotStatusNode>(context_, opencr_, lidar_);
  }
  if (options_.enable_system_agent) {
    system_agent_ = std::make_unique<srf_system_agent::SystemAgentNode>(context_, "diagnostics", options_.resource_period);
  }
  if (options_.enable_camera) {
    {  // 손목 RealSense 깊이 가공 (realsense-srf DepthProcessorNode, 사용자 2026-12-14) — 로봇 고유값만 여기서 넘긴다:
       //   바닥 맞춤 · 몸 상자는 거르기 설정 (*_realsense_ignore.json depth: …), 그리퍼 마스크는 그리퍼 벌림에 따라 장마다
      const std::filesystem::path calibration = calibration_dir(context_);
      detector::DepthIgnore cfg;
      {
        std::ifstream in(calibration / options_.detect_ignore_realsense);
        std::stringstream text;
        text << in.rdbuf();
        if (const auto json = in ? srf_engine::Json::parse(text.str()) : std::nullopt) cfg = detector::DetectIgnore::from_file(*json).depth;
      }
      depth_processor_ = std::make_unique<realsense_srf::DepthProcessorNode>(context_, "depth_processor", std::map<std::string, srf_engine::ParamValue>{
          {"color_topic", options_.camera_color_topic}, {"depth_topic", options_.camera_depth_topic},
          {"color_frame", options_.camera_color_frame}, {"depth_frame", options_.camera_depth_frame},
          {"color_hfov_deg", options_.camera_color_hfov_deg}, {"depth_hfov_deg", options_.camera_depth_hfov_deg},
          {"depth_vfov_deg", options_.camera_depth_vfov_deg},
          {"mask", cfg.gripper_mask}, {"floor_fit", cfg.floor_fit}, {"floor_z", -0.010},  // base_link 가 바닥 위 1 cm
          {"body_filter", cfg.body_x_max > cfg.body_x_min},
          {"body_box", std::vector<double>{cfg.body_x_min, cfg.body_x_max, cfg.body_y_abs}}});
      auto mask = std::make_shared<detector::GripperMask>((calibration / options_.gripper_mask).string());
      if (!mask->empty()) {
        depth_processor_->set_mask_provider([mask](const srf_tf::Buffer& tf, double stamp) {  // 그 시각 그리퍼 벌림 → 손목 카메라에 비친 손가락
          const double grip = tf.lookup_transform("link5", "gripper_left_link", stamp).transform.translation.y - 0.021;
          return mask->depth_at(grip);
        });
        // 포인트 클라우드: 같은 그리퍼를 컬러 영상 좌표로 — 그리퍼는 depth 최소 거리보다 가까워 점이 없어서, 그 뒤 점에 그리퍼 색이 칠해지지 않게 버린다
        if (realsense_node_)
          realsense_node_->set_mask_provider([mask](const srf_tf::Buffer& tf, double stamp) {
            const double grip = tf.lookup_transform("link5", "gripper_left_link", stamp).transform.translation.y - 0.021;
            return mask->at(grip);
          });
      }
    }
    // 물체 검출 (object_detector — YOLO 종류 · TSDF 3D 마커) 은 로봇 밖 PC 의 object-detector 프로그램이 한다 (사용자 2026-12-15).
    //   같은 노드 이름 · 서비스 · 토픽이라 미션은 그대로 — PC 가 로봇에 붙어 있어야 물체가 나온다
    vla_pilot_ = std::make_unique<VlaPilotNode>(context_, (calibration_dir(context_) / options_.aim_offset).string());  // 영상만 들고 있다가 미션이 vla_pick 을 부를 때만 서버에 묻는다
  }
  mission_manager_ = std::make_unique<MissionManagerNode>(context_, robot_footprint_, options_.aim_offset,
                                                     options_.camera_color_hfov_deg);  // 분리수거 미션 (examples/recycling-ws/docs/mission.md)

  std::vector<std::string> controller_plugins{"joint_state_broadcaster", "diff_drive_controller"};
  if (options_.enable_arm) {
    controller_plugins.push_back("joint_trajectory_controller");
    controller_plugins.push_back("arm_command_controller");
  }
  std::map<std::string, srf_engine::ParamValue> controller_params{
      {"update_rate", 100.0},
      {"controller_plugins", controller_plugins},
      {"joint_state_broadcaster.type",
       std::string("joint_state_broadcaster/JointStateBroadcaster")},
      {"joint_trajectory_controller.type",
       std::string("joint_trajectory_controller/JointTrajectoryController")},
      {"joint_trajectory_controller.joints",
       std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}},
      {"joint_trajectory_controller.goal_time_tolerance", 0.5},
      {"joint_trajectory_controller.command_topic", std::string("arm_joint_command_moveit")},  // → joint_state_mux → arm_command_controller
      {"diff_drive_controller.type", std::string("diff_drive_controller/DiffDriveController")},
      {"diff_drive_controller.wheel_separation", options_.wheel_separation},
      {"diff_drive_controller.wheel_radius", options_.wheel_radius},
      {"diff_drive_controller.left_wheel", std::string("wheel_left_joint")},
      {"diff_drive_controller.right_wheel", std::string("wheel_right_joint")},
      {"diff_drive_controller.cmd_vel_topic", std::string("cmd_vel")},
      {"diff_drive_controller.odom_topic", std::string("odom")},
      {"diff_drive_controller.odom_frame", std::string("odom")},
      {"diff_drive_controller.base_frame", std::string("base_footprint")},
      {"diff_drive_controller.publish_tf", false},
      {"diff_drive_controller.command_timeout", 0.5},
      {"diff_drive_controller.odom_publish_rate", 50.0},
      {"arm_command_controller.type",
       std::string("forward_command_controller/ForwardCommandController")},
      {"arm_command_controller.joints",
       std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}},
      {"arm_command_controller.command_topic", std::string("arm_joint_command")},
      {"arm_command_controller.auto_activate", true}};  // 늘 켠다 — 누가 팔을 움직일지는 joint_state_mux 우선순위 (MoveIt 10 · 손 조작 100)
  if (!options_.enable_arm) {
    controller_params.erase("joint_trajectory_controller.type");
    controller_params.erase("joint_trajectory_controller.joints");
    controller_params.erase("joint_trajectory_controller.goal_time_tolerance");
    controller_params.erase("joint_trajectory_controller.command_topic");
    controller_params.erase("arm_command_controller.type");
    controller_params.erase("arm_command_controller.joints");
    controller_params.erase("arm_command_controller.command_topic");
    controller_params.erase("arm_command_controller.auto_activate");
  }
  // 팔 관절 한계 (MoveIt 과 arm_servo 가 같이 쓴다)
  const std::vector<double> arm_lower_limits(kArmLower.begin(), kArmLower.end());  // 네 관절 모두 ±180° (mission_policy.hpp — ROBOTIS ±0.57π 등 → 사용자 2026-12-10 "다 풀어봐")
  const std::vector<double> arm_upper_limits(kArmUpper.begin(), kArmUpper.end());
  if (options_.enable_arm) {
    joint_mux_ = std::make_unique<srf_mux::JointStateMuxNode>(context_, "joint_state_mux");  // 기본: moveit 10 · servo 40 · mission 50 · teleop 100 → arm_joint_command
    arm_servo_ = std::make_unique<srf_manipulation::ArmServoNode>(
        context_, "arm_servo",
        std::map<std::string, srf_engine::ParamValue>{{"lower_limits", arm_lower_limits}, {"upper_limits", arm_upper_limits}});
  }
  controller_manager_ = std::make_unique<srf_control::ControllerManagerNode>(
      context_, "controller_manager", controller_params, opencr_node_->control());

  ekf_ = std::make_unique<srf_localization::EkfNode>(
      context_, "ekf_filter_node",
      std::map<std::string, srf_engine::ParamValue>{
          // robot_localization 표준: 바퀴는 직진·회전 속도, IMU 는 회전 속도 (자이로).
          // 바퀴 각도(5)를 그대로 믿으면 미끄러짐으로 방향이 계속 틀어진다 — 벽이 먼 곳(스캔 매칭 거절)에서 Nav 가 빗나갔다.
          {"odom0", std::string("odom")},
          {"odom0_config", ekf_config({6, 11})},
          {"imu0", std::string("imu")},
          {"imu0_config", ekf_config({11})},
          {"frequency", 50.0},
          {"publish_tf", true}});

  if (options_.enable_robot_state_publisher) {
    robot_state_ = std::make_unique<srf_tf::RobotStatePublisherNode>(
        context_, "robot_state_publisher",
        std::map<std::string, srf_engine::ParamValue>{{"robot_description", urdf_}});
  }

  if (options_.enable_moveit) {
    std::map<std::string, srf_engine::ParamValue> moveit_parameters{
        {"base_link", std::string("base_link")},
        {"tip_link", std::string("end_effector_link")},
        {"joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}},
        {"lower_limits", arm_lower_limits},
        {"upper_limits", arm_upper_limits},
        {"gripper_limits", std::vector<double>{-0.010, 0.019}},
        {"min_tcp_z", -0.005},  // base_link 기준 — base_link 가 바닥 위 1 cm 라 기본 0.02 는 바닥 위 3 cm 아래 (바닥 물체 쓸기·집기) 를 거부했다. 바닥 위 5 mm 까지  // URDF gripper_left_joint 범위 (-0.010 = 끝까지 닫기)
        {"max_joint_speed", 0.35},
        {"max_joint_accel", 1.0},
        {"cartesian_speed", 0.08},
        {"cartesian_accel", 0.25},
        {"sample_time", 0.05},
        {"kinematics.plugin", std::string("srf_moveit/ArmChainKinematics")},
        {"planner.plugin", std::string("srf_moveit/CartesianPlanner")},
        {"controller_manager.plugin", std::string("srf_moveit/SimpleControllerManager")},
        {"controller_manager.action",
         std::string("joint_trajectory_controller/follow_joint_trajectory")},
        {"controller_manager.manual_controller", std::string("")}};  // 손 조작 컨트롤러를 끄지 않는다 (joint_state_mux 가 고른다)
    {  // 이름 붙은 팔 자세 (stow · cruise …) — artifacts/rl_recycling/configs/poses/manipulator.json 을 moveit_planner 에 (preset 이름으로 찾는다)
      std::string error;
      std::vector<std::string> names;
      for (const auto& pose : load_arm_poses(configs_dir(context_), error)) {
        names.push_back(pose.name);
        moveit_parameters["poses." + pose.name] = std::vector<double>(pose.joints.begin(), pose.joints.end());
      }
      if (!error.empty()) std::fprintf(stderr, "[engine] 팔 자세: %s\n", error.c_str());
      moveit_parameters["pose_names"] = names;
    }
    // nav2처럼 planning(planner)과 실행(executor)을 별도 노드로 나눈다.
    auto planner_parameters = moveit_parameters;
    for (const auto& [name, value] : options_.moveit_planner) planner_parameters[name] = value;
    if (!options_.srdf_path.empty()) planner_parameters["robot_description_semantic"] = read_text(options_.srdf_path);
    moveit_planner_ = std::make_unique<srf_manipulation::MoveItPlannerNode>(
        context_, "moveit_planner", planner_parameters);
    if (!options_.esdf.empty() && camera_ != nullptr && options_.enable_camera) {
      auto& parameters = context_.parameters();
      auto esdf = options_.esdf;
      esdf["enable_esdf"] = parameters.get("moveit_planner", "read_esdf_world");
      esdf_ = std::make_unique<srf_point_cloud_reconstruction::EsdfNode>(context_, "esdf", esdf);
      parameters.add_on_change("moveit_planner", "read_esdf_world", [&parameters](const srf_engine::ParamValue& on) { parameters.set("esdf", "enable_esdf", on); });
    }
    moveit_executor_ = std::make_unique<srf_manipulation::MoveItExecutorNode>(
        context_, "moveit_executor", moveit_parameters);
    auto group_parameters = moveit_parameters;
    for (const auto& [name, value] : options_.move_group) group_parameters[name] = value;
    move_group_ = std::make_unique<srf_manipulation::MoveGroupNode>(
        context_, "move_group", group_parameters);
  }

  if (options_.enable_map) {
    // 재구성 노드 (3D 지도 map_surface) 는 SLAM 에 필요 없다 (사용자 2026-12-17): cartographer 가 카메라의 구름을 바로 받는다 — Pi 에서 한 장 23 ~ 200 ms 를 아낀다.
    //   3D 지도가 필요할 때만 RL_RECYCLING_MAP_SURFACE=1 로 켠다 (SLAM 이 idle 이면 쉰다 — slam_status). PC 의 object-detector 와 같이 띄우면 points 가 두 군데서 나온다
    // shortcut: Pi (CPU 만) 에서 돌게 칸을 3 cm 로 (PC 는 1 cm) — 작은 물체 모양이 뭉개진다, 로봇에 GPU 가 생기거나 물체 마커가 필요하면 줄인다
    if (slam_camera_ && srf_engine::env::get("RL_RECYCLING_MAP_SURFACE", "0") == "1") {
      reconstruction_ = std::make_unique<srf_point_cloud_reconstruction::PointCloudReconstructionNode>(
          context_, "point_cloud_reconstruction",
          std::map<std::string, srf_engine::ParamValue>{
              {"slam_status_topic", std::string("slam_status")}, {"voxel_size", 0.03}, {"truncation", 0.09}});
    }
    const std::string visual_topic = srf_engine::env::get("RL_RECYCLING_VISUAL_TOPIC", lidar_ == nullptr && camera_ != nullptr ? "camera/depth/color/points" : "off");
  if (srf_engine::env::get("RL_RECYCLING_SLAM_REMOTE", "0") == "1") {
      // cartographer 는 PC 에서 (recycling-ws/cartographer · run-cartographer.sh) — Pi CPU 를 아낀다. 같은 이름 (cartographer_node) 으로 붙어 map_catalog 가 그대로 부른다
      std::printf("[rl_recycling] slam: cartographer 는 PC 에서 (RL_RECYCLING_SLAM_REMOTE=1)\n");
    } else {
      cartographer_ = std::make_unique<srf_cartographer::CartographerNode>(
          context_, "cartographer_node",
          cartographer_parameters({.mode = options_.slam ? "mapping" : "idle", .lidar = lidar_ != nullptr, .scan_topic = options_.scan_topic,
                                   .points_topic = srf_engine::env::get("RL_RECYCLING_POINTS_TOPIC", slam_camera_ ? "camera/depth/color/points" : ""),
                                   .visual_topic = visual_topic, .map_surface = slam_camera_ && !reconstruction_}));
    }
    map_server_ = std::make_unique<srf_map::MapServerNode>(
        context_, "map_server",
        std::map<std::string, srf_engine::ParamValue>{{"maps_directory", options_.maps_dir}});
    map_saver_ = std::make_unique<srf_map::MapSaverNode>(
        context_, "map_saver",
        std::map<std::string, srf_engine::ParamValue>{{"maps_directory", options_.maps_dir}});
    // 지도 마커·구역: 지도 폴더의 markers.yaml을 map_catalog가 같이 불러오고 저장한다
    map_marker_ = std::make_unique<srf_map::MapMarkerNode>(context_, "map_marker");
    map_catalog_ = std::make_unique<srf_map::MapCatalogNode>(
        context_, "map_catalog",
        std::map<std::string, srf_engine::ParamValue>{
            {"maps_directory", options_.maps_dir},
            {"map_server", std::string("map_server")},
            {"map_saver", std::string("map_saver")},
            {"list_period", 1.0},
            // 영속: 마지막 지도·위치 (SLAM 으로 새로 만들 때는 이어 받지 않는다)
            {"state_file", options_.map_state_file},
            {"restore", options_.slam ? std::string("off") : options_.map_restore},
            {"startup_map", options_.startup_map},
            {"default_map", options_.default_map}});
    map_merge_ = std::make_unique<srf_cartographer::MapMergeNode>(context_, "map_merge", std::map<std::string, srf_engine::ParamValue>{{"maps_directory", options_.maps_dir}});  // 저장된 지도 여럿 → 새 지도, 부를 때만 돈다
  }

  if (options_.enable_nav2) {
  // 로봇 몸 (Nav2 footprint, base_footprint 기준): 로봇 모델에서 (robot_body.hpp) — 앞 0.086 · 뒤 0.197 · 옆 0.153 (바퀴).
  //   원점 (바퀴 축) 이 앞쪽이라 원 (robot_radius) 으로는 회전·후진 때 뒤 꼭짓점 (반경 0.24 m) 이 벽·상자에 닿는다.
  // 주면 Nav2 처럼 robot_radius 는 안 쓰고, inscribed (0.086) 로 팽창하고 controller·spin·backup 이 자세마다 몸 다각형으로 충돌을 본다.
  const std::string footprint = footprint_string(robot_footprint_);
  const auto layers = [this](std::vector<std::string> first, const std::vector<std::string>& last) {  // 있는 센서의 층만 끼운다
    if (lidar_ != nullptr) first.push_back("obstacle_layer");
    if (slam_camera_) first.push_back("voxel_layer");
    first.insert(first.end(), last.begin(), last.end());
    return first;
  };
  global_costmap_ = std::make_unique<srf_nav::CostmapNode>(
      context_, "global_costmap",
      std::map<std::string, srf_engine::ParamValue>{
          {"global_frame", std::string("map")},
          {"robot_base_frame", std::string("base_footprint")},
          // keepout_filter·speed_filter: 지도 마커의 keepout·speed 구역 (Nav2 costmap filter 대응)
          // 라이다가 있으면 obstacle_layer: 상자는 밀거나 치우지 않는 동적 장애물이다 — 돌아가는 길을 planner 가 내고, 없으면 미션이 기다린다 (drive)
          // 카메라 SLAM 이면 3D 층 (voxel_layer) 도: 불러온 3D 지도 (map_surface_loaded) 만. global 은 매핑한 지도 기준으로만 (사용자 2026-12-18) —
          //   지금 보는 구름은 local costmap 에만 (넣었더니 카메라 시야의 카펫 잡음이 큰 덩어리로 칠해져 길을 막았다). map_surface 도 뺀다: localization 중엔 지금 한 장이다
          // voxel_layer 의 known_items: 미션이 내는, 지도에 오른 물건 (라이다보다 낮다)
          {"plugins", slam_camera_ ? layers({"static_layer"}, {"keepout_filter", "inflation_layer", "speed_filter"})
                                   : layers({"static_layer"}, {"voxel_layer", "keepout_filter", "inflation_layer", "speed_filter"})},
          {"point_cloud_sources", slam_camera_ ? std::vector<std::string>{"map_surface_loaded", "known_items"} : std::vector<std::string>{"known_items"}},
          {"map_surface_loaded.topic", std::string("map_surface_loaded")},
          // 높이 구간은 cartographer 가 2D 지도에 쓰는 것과 같이 (0.05 ~ 0.5 m 위 · 아래는 바닥). 층은 5 cm × 12 = 0.6 m
          {"min_obstacle_height", 0.05},
          {"max_obstacle_height", 0.5},
          {"z_resolution", 0.05},
          {"z_voxels", std::int64_t{slam_camera_ ? 12 : 0}},
          {"update_frequency", 1.0},  // 지도 (구름) 가 바뀔 때만 다르다 — 자주 다시 칠할 까닭이 없다
          {"observation_sources", std::vector<std::string>{"scan"}},
          {"scan.topic", options_.scan_topic},
          {"resolution", 0.05},
          // 미로(2.4 x 2.0 m)가 작아 예전 값(반경 0.22 · 팽창 0.55)이면 통로가 다 막혔다. footprint 가 있으면 막힌 띠는 inscribed 뿐이다
          {"robot_radius", 0.11},  // footprint 가 있으면 안 쓴다 (Nav2 와 같이)
          {"footprint", footprint},
          // 막힌 띠는 footprint inscribed 뿐 (좁은 통로도 지난다). 최소값으로 (사용자 지시 2026-12-09, local 과 같게)
          //   주의: 2026-12-07 에 0.25 · 4.0 으로 키웠던 까닭 — 0.1 이면 경로가 벽에 붙어 제자리 회전 때 몸 뒤 모서리 (반경 0.24 m) 가 벽 끝 기둥에 닿았다
          // 다시 0.25 · 3.0 (사용자 2026-12-16): 0.1 이면 벽 10 cm 밖은 비용 0 이라 planner 가 벽에 붙은 길을 냈다 (칸막이 끝 · 벽 옆 페트에 바퀴를 긁었다).
          //   막힌 띠는 그대로 inscribed 라 좁은 통로도 지난다 — 넓은 곳에서만 가운데로
          {"inflation_radius", 0.25},
          {"cost_scaling_factor", 3.0}});
  local_costmap_ = std::make_unique<srf_nav::CostmapNode>(
      context_, "local_costmap",
      std::map<std::string, srf_engine::ParamValue>{
          {"global_frame", std::string("odom")},
          {"robot_base_frame", std::string("base_footprint")},
          // 카메라 SLAM 이면 지금 보는 뎁스 구름을 장애물로 (사용자 2026-12-18: 라이다 없이 벽에 박았다). 매 장 바꿔 넣어 지금 보이는 것만 남는다
          {"plugins", layers({}, {"inflation_layer"})},
          {"point_cloud_sources", std::vector<std::string>{"camera_points"}},
          {"camera_points.topic", std::string("camera/depth/color/points")},
          {"cloud_min_range", 0.3},  // 그리퍼가 카메라 앞 30 cm 안에 찍힌다 · D435 도 그 안은 못 잰다
          {"min_obstacle_height", 0.05},
          {"max_obstacle_height", 0.5},
          {"z_voxels", std::int64_t{0}},  // 2D 로만 막는다 (controller 는 2D 로 본다)
          {"observation_sources", std::vector<std::string>{"scan"}},
          {"scan.topic", options_.scan_topic},
          {"rolling_window", true},
          {"width", 1.0},  // 최소값으로 (사용자 지시 2026-12-06): 몸 둘레 1 x 1 m 만 본다
          {"height", 1.0},
          {"resolution", 0.05},
          {"update_frequency", 10.0},
          // 라이다로 본 박스·사람은 controller 가 몸 다각형(footprint)으로 피한다 — 원 반경을 키우지 않아도 된다
          {"robot_radius", 0.11},  // footprint 가 있으면 안 쓴다 (Nav2 와 같이)
          {"footprint", footprint},
          {"inflation_radius", 0.1},  // 최소값으로 (사용자 지시 2026-12-06)
          {"cost_scaling_factor", 1.0}});

  planner_ = std::make_unique<srf_nav::PlannerServerNode>(
      context_, *global_costmap_, "planner_server",
      std::map<std::string, srf_engine::ParamValue>{
          {"plan_3d", false},  // 바퀴 로봇: global costmap 에 3D 층이 있어도 2D 로 찾는다 (3D 탐색은 저장 지도의 벽을 모른다 — 시험: 셋째 목표를 자주 못 갔다)
          {"planner_plugins", std::vector<std::string>{"GridBased", "Theta", "Smac2D",
                                                       "SmacHybrid"}},
          {"GridBased.plugin", std::string("nav2_navfn_planner::NavfnPlanner")},
          {"Theta.plugin", std::string("nav2_theta_star_planner::ThetaStarPlanner")},
          {"Smac2D.plugin", std::string("nav2_smac_planner::SmacPlanner2D")},
          {"SmacHybrid.plugin", std::string("nav2_smac_planner::SmacPlannerHybrid")},
          {"SmacHybrid.minimum_turning_radius", 0.2}});

  srf_nav::ControllerRegistry controller_registry =
      srf_nav::builtin_controllers();
  // RPP (2026-12-08 실기): MPPI 로 두 판 돌려 보니 제자리 한 바퀴 넘게 5번 (RPP 판 0번) · 넣은 수도 같거나 적어 되돌렸다
  std::string follow_plugin =
      "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController";
  controller_ = std::make_unique<srf_nav::ControllerServerNode>(
      context_, *local_costmap_, "controller_server",
      std::map<std::string, srf_engine::ParamValue>{
          {"controller_plugins", std::vector<std::string>{"FollowPath"}},
          {"FollowPath.plugin", follow_plugin},
          {"FollowPath.desired_linear_vel", 0.26},  // 로봇 최대 선속도(0.26)까지 — 1배속에서 너무 느리다는 사용자 지시 (2026-12-06)
          {"FollowPath.lookahead_dist", 0.35},
          {"FollowPath.use_collision_detection", true},
          // 후진 (nav2 allow_reversing): 평소엔 끄고 제자리 회전 출발 — 2D planner 경로엔 후진 표시 (cusp) 가 없어 켜 두면 갈 곳이 뒤일 때마다 후진해 벽에 걸렸다.
          //   회수통에서 나갈 때의 후진은 미션이 스스로 한다 (drive_once 의 exit_via_)
          {"FollowPath.allow_reversing", false},
          {"FollowPath.use_rotate_to_heading", true},
          {"FollowPath.rotate_to_heading_min_angle", 0.35},
          // 제자리 회전은 천천히 (기본 1.8 rad/s): 실기 (2026-12-08) 빠르게 돌면 카펫에서 바퀴가 미끄러지고 스캔 매칭이 따라가지 못해
          //   위치가 틀어지고 → 틀어진 위치로 또 돌아 gate 둘레에서 26 바퀴를 돌았다 (사용자: "localization 의 쥐약은 회전")
          {"FollowPath.rotate_to_heading_angular_vel", 0.6},
          {"FollowPath.max_angular_accel", 1.0},
          // 덜 느려지게 (사용자 지시 2026-12-07 "빠르게 다니고"): 굽은 길 감속은 반경 0.3 m 아래만 · 목표 앞 감속은 0.3 m 부터
          {"FollowPath.regulated_linear_scaling_min_radius", 0.3},
          {"FollowPath.regulated_linear_scaling_min_speed", 0.10},
          {"FollowPath.approach_velocity_scaling_dist", 0.3},
          {"FollowPath.min_approach_linear_velocity", 0.08},
          {"cmd_vel_topic", std::string("cmd_vel_nav")},
          {"controller_frequency", 50.0},
          // 상자 앞에서 서면 이만큼은 놓지 않는다: bt_navigator 가 새 costmap (1 Hz) 으로 다시 계획할 (1 s 마다) 때까지
          {"failure_tolerance", 3.0},
          {"progress_checker.movement_time_allowance", 60.0},  // 얼마나 기다릴지는 미션이 정한다 (drive.blocked_wait_s)
          {"general_goal_checker.xy_goal_tolerance", 0.20},
          {"general_goal_checker.yaw_goal_tolerance", 0.35},
          {"max_linear_accel", 0.0},
          {"max_angular_accel", 0.0}},
      controller_registry);
  // local_costmap 을 주면 spin·backup 도 footprint 로 돌/물러날 자리를 보고, 닿으면 멈추고 실패한다
  behavior_ = std::make_unique<srf_nav::BehaviorServerNode>(
      context_, *local_costmap_, "behavior_server", std::map<std::string, srf_engine::ParamValue>{{"cmd_vel_topic", std::string("cmd_vel_nav")}});
  bt_navigator_ = std::make_unique<srf_nav::BtNavigatorNode>(
      context_, "bt_navigator",
      std::map<std::string, srf_engine::ParamValue>{{"replanning_period", 1.0},
                                               {"replan_through_poses", true},  // 상자가 길에 들어오면 돌아가는 길로
                                               {"number_of_recoveries", std::int64_t{3}},
                                               {"recovery_backup", true}});
  // 탐사: SLAM 지도의 프론티어를 따라 돈다 (viz 등에서 부른다)
  explorer_ = std::make_unique<srf_nav::FrontierExplorerNode>(
      context_, "explore", std::map<std::string, srf_engine::ParamValue>{{"robot_base_frame", std::string("base_footprint")}});
  nav_cell_planner_ = std::make_unique<NavCellPlannerNode>(context_);  // 셀 사이 이동 (bt_navigator 의 navigate_through_poses)
  }  // enable_nav2

  std::vector<std::string> mux_topics{"teleop"};
  if (options_.enable_nav2) mux_topics.push_back("navigation");
  if (mission_manager_) mux_topics.push_back("recycle");  // mission_manager 가 물건 · 회수통에 붙는 걸음
  // diagnostics (노드마다 · 드라이버) → diagnostics_agg · diagnostics_toplevel_state
  diagnostic_aggregator_ = std::make_unique<srf_engine::nodes::DiagnosticAggregatorNode>(context_);
  mux_ = std::make_unique<srf_mux::TwistMuxNode>(
      context_, "twist_mux",
      std::map<std::string, srf_engine::ParamValue>{
          {"cmd_vel_out", std::string("cmd_vel_mux")},
          {"topics", mux_topics},
          {"navigation.topic", std::string("cmd_vel_nav")},
          {"navigation.priority", std::int64_t{10}},
          {"navigation.timeout", 0.3},
          {"recycle.topic", std::string("cmd_vel_recycle")},
          {"recycle.priority", std::int64_t{50}},
          {"recycle.timeout", 0.5},
          {"teleop.topic", std::string("cmd_vel_teleop")},
          {"teleop.priority", std::int64_t{100}},
          {"teleop.timeout", 0.5}});
  smoother_ = std::make_unique<srf_nav::VelocitySmootherNode>(
      context_, "velocity_smoother",
      std::map<std::string, srf_engine::ParamValue>{
          {"cmd_vel_in_topic", std::string("cmd_vel_mux")},
          {"cmd_vel_out_topic", options_.enable_collision_monitor ? std::string("cmd_vel_smoothed")
                                                                  : std::string("cmd_vel")},
          {"max_linear_accel", 0.5},
          {"max_angular_accel", 2.0},
          {"max_linear_speed", 0.26},
          {"max_angular_speed", 1.0},  // 모든 회전 상한 (Nav2 · 미션 turn 1.6 포함) — 빠른 회전이 localization 을 깼다 (실기 2026-12-08)
          {"frequency", 100.0},
          {"input_timeout", 0.5}});
  if (options_.enable_collision_monitor) {
  collision_ = std::make_unique<srf_nav::CollisionMonitorNode>(
      context_, "collision_monitor",
      std::map<std::string, srf_engine::ParamValue>{
          {"cmd_vel_in_topic", std::string("cmd_vel_smoothed")},
          {"cmd_vel_out_topic", std::string("cmd_vel")},
          {"scan.topic", std::string("scan")},
          {"PolygonSlow.slowdown_ratio", 0.6},
          // 미로 (칸 0.75 m) 에서 기본 정지 다각형 (몸 중심 앞 0.30 m = 몸 앞 23 cm) 은 모퉁이마다 벽을 잡아 RPP 가 0.13 m/s 로 밀어도 0 이 되어
          //   60 초 갇혔다 (2026-12-07, bag 으로 확인) → 몸 앞 6 cm · 옆 1 cm 만 세우고, 감속은 몸 앞 20 cm · 옆 4 cm
          {"PolygonStop.points", stop_polygon(robot_footprint_)},
          {"PolygonSlow.points", slow_polygon(robot_footprint_)},
          // 회전이 답답하다 (사용자 지시 2026-12-07): 미로는 늘 벽이 가까워 감속 다각형이 제자리 회전을 1.6 → 0.96 rad/s 로 줄였다
          {"slowdown_rotation", false},
          {"rotation_clearance", farthest(robot_footprint_) + 0.01},  // 뒤 모서리가 가장 멀다 (0.238) — 기본값 0.22 는 그것보다 작다
          {"rotation_escape_ratio", 1.0},  // 정지 다각형 안이라도 몸 둘레가 rotation_clearance 만큼 비면 제 속도로 돈다
          {"ignore_collision_during_teleop", true},
          // mission_manager 가 물건 · 회수통에 붙는 걸음 (3–6 cm/s): 충돌 감시는 대상을 장애물로 보고 세운다 → 이 토픽 동안은 끈다
          {"ignore_topics", std::vector<std::string>{"cmd_vel_recycle"}}});
  }

  // 센서 · 제어는 드라이버 노드가 context 의 매니저에 이미 붙였다. 컨트롤러 갱신만 제어 루프에 건다
  context_.devices().set_control_hook(
      [this](double time, double period) { controller_manager_->update(time, period); },
      options_.control_period);
}

Engine::~Engine() {
  stop();
  // start()가 실패해 started_가 false여도 카메라 스트림은 정리한다.
  if (camera_ != nullptr) {
    camera_->stop();
  }
}

bool Engine::start() {
  if (started_) {
    return false;
  }
  if (!context_.devices().start()) {
    return false;
  }
  started_ = true;
  // 연결은 reader 스레드가 비동기로 연다. 시작 시 한 번 상태를 찍어 두고,
  // 이후에는 RobotStatusNode diagnostics가 1초마다 갱신한다.
  const bool opencr_ok = opencr_.is_connected();
  const char* lidar_state = lidar_ == nullptr ? "off" : (lidar_->is_connected() ? "yes" : "no");
  const char* camera_state = camera_ == nullptr ? "off"
                              : (!options_.enable_camera ? "off" : (camera_->is_connected() ? "yes" : "no"));
  std::fprintf(stderr, "[rl_recycling] hardware: %s (opencr=%s lidar=%s camera=%s)\n",
               is_connected() ? "connected" : "waiting", opencr_ok ? "yes" : "no",
               lidar_state, camera_state);
  return true;
}

std::uint64_t Engine::sensor_missed() const { return context_.devices().sensor_counts().missed; }

std::uint64_t Engine::control_missed() const { return context_.devices().control_counts().missed; }

double Engine::slam_lag() const { return cartographer_ ? cartographer_->scan_lag() : 0.0; }

bool Engine::is_connected() const {
  if (!opencr_.is_connected()) {
    return false;
  }
  if (lidar_ != nullptr && !lidar_->is_connected()) {
    return false;
  }
  if (camera_ != nullptr && options_.enable_camera && !camera_->is_connected()) {
    return false;
  }
  return true;
}

void Engine::connect_hardware() {
  if (!opencr_.is_connected()) {
    opencr_.connect();
  }
  if (lidar_ != nullptr && !lidar_->is_connected()) {
    lidar_->connect();
  }
  if (camera_ != nullptr && options_.enable_camera && !camera_->is_connected()) {
    camera_->connect();
  }
}

void Engine::disconnect_hardware() {
  if (opencr_.is_connected()) {
    opencr_.disconnect();
  }
  if (lidar_ != nullptr && lidar_->is_connected()) {
    lidar_->disconnect();
  }
  if (camera_ != nullptr && options_.enable_camera && camera_->is_connected()) {
    camera_->disconnect();
  }
}

void Engine::stop() {
  if (!started_) {
    return;
  }
  mission_manager_.reset();  // 먼저: 스킬이 도는 채로 노드 · 센서가 사라지면 그 스레드가 지워진 것을 만진다
  context_.devices().stop();
  if (lidar_ != nullptr) {
    lidar_->stop();
  }
  if (camera_ != nullptr) {
    camera_->stop();
  }
  opencr_.stop();
  started_ = false;
}

void Engine::log_status() {
  const auto now = std::chrono::steady_clock::now();
  if (last_status_.time_since_epoch().count() != 0 &&
      now - last_status_ < std::chrono::seconds(5)) {
    return;
  }
  last_status_ = now;
  if (cartographer_) {
    const auto map_odom = cartographer_->map_to_odom();
    std::printf("[rl_recycling] slam: mode=%s scans=%d rejected=%d localized=%s cells=%zu "
                "map_odom=%.3f,%.3f,%.1fdeg loops=%zu\n",
                cartographer_->mode().c_str(), cartographer_->scans(), cartographer_->rejected(),
                cartographer_->localized() ? "yes" : "no", cartographer_->map_cells(), map_odom[0], map_odom[1],
                map_odom[2] * 180.0 / 3.141592653589793, cartographer_->loop_closures());
    std::fflush(stdout);
  }
  if (ekf_) {  // EKF 가 측정을 버리면(늦음·거절) odom TF 가 멈춘다 — 위치 추정 문제를 가려내려고
    std::printf("[rl_recycling] ekf: late=%llu rejected=%llu\n", static_cast<unsigned long long>(ekf_->late()),
                static_cast<unsigned long long>(ekf_->rejected()));
    std::fflush(stdout);
  }
}

}  // namespace rl_recycling
