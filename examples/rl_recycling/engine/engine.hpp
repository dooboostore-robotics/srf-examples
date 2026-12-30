#pragma once

#include <chrono>
#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"

namespace srf_control {
class ControllerManagerNode;
}
namespace srf_point_cloud_reconstruction {
class EsdfNode;
class PointCloudReconstructionNode;
}
namespace srf_cartographer {
class CartographerNode;
class MapMergeNode;
}
namespace srf_system_agent {
class SystemAgentNode;  // 장비 CPU·RAM·GPU → diagnostics, system/command · 터미널
}
namespace srf_map {
class MapMarkerNode;
}
namespace srf_engine::nodes {
class DiagnosticAggregatorNode;
}
namespace srf_mux {
class TwistMuxNode;
class JointStateMuxNode;
}
namespace srf_localization {
class EkfNode;
}
namespace srf_tf {
class RobotStatePublisherNode;
}
namespace srf_manipulation {
class ArmServoNode;
class MoveGroupNode;
class MoveItPlannerNode;
class MoveItExecutorNode;
}
namespace srf_map {
class MapCatalogNode;
class MapSaverNode;
class MapServerNode;
}
namespace srf_nav {
class BehaviorServerNode;
class BtNavigatorNode;
class CollisionMonitorNode;
class ControllerServerNode;
class CostmapNode;
class FrontierExplorerNode;
class PlannerServerNode;
class VelocitySmootherNode;
}

namespace opencr_srf {
class OpenCrBaseHardware;
class EStopNode;
class OpenCrNode;
}  // namespace opencr_srf
namespace lds03_srf {
class LdsBaseHardware;
class Lds03Node;
}  // namespace lds03_srf
namespace realsense_srf {
class RealSenseBaseHardware;
class RealSenseNode;
class DepthProcessorNode;
}  // namespace realsense_srf

namespace rl_recycling {

class RobotStatusNode;
class MissionManagerNode;
class VlaPilotNode;
class NavCellPlannerNode;

struct EngineOptions {
  std::string urdf_path;
  std::string maps_dir;
  // 영속 (다시 켜도 이어진다)
  std::string map_state_file;  // 마지막 지도·위치 (maps/map.json). 빈 문자열 = 저장 안 함
  std::string aim_offset = "offset/real_vla_gripper_offset.json";  // artifacts/rl_recycling/configs/ 의 그리퍼 조준 offset (시뮬레이터는 sim_)
  std::string detect_ignore_realsense = "detector/real_realsense_ignore.json";  // artifacts/rl_recycling/configs/ 의 카메라별 검출 거르기 (클래스별 넓이 · 버림, 시뮬레이터는 sim_)
  std::string gripper_mask = "detector/real_realsense_gripper_ignore_mask.json";  // artifacts/rl_recycling/configs/ 의 손목 RealSense 그리퍼 무시 영역 (시뮬레이터는 따로 잰 것)
  std::string map_restore = "map_and_pose";  // 켤 때: map_and_pose (실기) | map (시뮬레이터: 위치는 출발 마커) | off
  std::string startup_map;     // 켤 때 이 지도를 강제 (--map). 빈 문자열 = 마지막 지도
  std::string default_map;     // 마지막 지도가 없을 때
  bool slam = false;
  bool enable_moveit = true;
  bool enable_map = true;
  bool enable_nav2 = true;   // Nav2/costmap/planner/controller/explorer
  bool enable_collision_monitor = true;  // 텔레옵/주행 cmd_vel 충돌 감시
  bool enable_arm = true;
  bool enable_status = true;
  bool enable_system_agent = true;  // 이 장비의 CPU·RAM·GPU 등을 diagnostics 로 (노드 system_agent)
  double resource_period = 1.0;
  bool enable_robot_state_publisher = true;
  bool enable_camera = true;
  // 검출기 서버 (tools/detect_server.py: 물체·회수통 bbox + AprilTag) — 미션 (2v) 이 쓴다
  // 팔 둘레의 3D 지도 (configs/rl_recycling.yaml 의 esdf · moveit_planner · move_group): 비어 있으면 esdf 노드를 띄우지 않는다.
  //   켜고 끄는 것은 moveit_planner 의 read_esdf_world 하나 — esdf 의 enable_esdf 는 그것을 따라간다
  std::string srdf_path;
  std::map<std::string, srf_engine::ParamValue> esdf, moveit_planner, move_group;
  double wheel_radius = 0.033;
  double wheel_separation = 0.287;

  std::string scan_topic = "scan";
  std::string scan_frame = "base_scan";
  double scan_period = 0.1;
  std::string imu_topic = "imu";
  std::string imu_frame = "imu_link";
  double imu_period = 0.02;
  std::string camera_color_topic = "camera/color/image_raw";
  std::string camera_depth_topic = "camera/depth/image_rect_raw";
  std::string camera_color_frame = "camera_color_optical_frame";
  std::string camera_depth_frame = "camera_depth_optical_frame";
  // 픽셀 → 3D. 실기 D435 기본, 시뮬레이터는 렌더 화각을 넣는다.
  double camera_color_hfov_deg = 70.36;  // 실기 D435 공장 보정값 (object-detector 의 detector::CameraModel 과 같다)
  double camera_depth_hfov_deg = 89.90;
  double camera_depth_vfov_deg = 58.63;
  double camera_period = 1.0 / 60.0;        // 새 프레임 확인 주기 — 스트림 (기본 30 fps) 보다 빨라야 프레임을 안 놓친다. 발행은 새 프레임마다
  double camera_depth_period = 1.0 / 30.0;  // depth 30Hz (640x360)
  double control_read_period = 0.02;
  double control_write_period = 0.02;
  double control_period = 0.01;
};

// 실기/시뮬레이터 공통 엔진.
// 외부에서 Hardware(OpenCR/LDS/RealSense)를 주입하면
// Control/Sensor/nav2/MoveIt/로봇 상태를 조립한다.
class Engine {
 public:
  Engine(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, lds03_srf::LdsBaseHardware* lidar,
         EngineOptions options, realsense_srf::RealSenseBaseHardware* camera = nullptr);
  ~Engine();

  Engine(const Engine&) = delete;
  Engine& operator=(const Engine&) = delete;

  bool start();
  void stop();
  void log_status();

  // OpenCR/LDS/RealSense가 모두 연결됐는지. 선택 하드웨어(NULL/비활성)는 통과한다.
  [[nodiscard]] bool is_connected() const;
  // 링크만 연결/해제한다. 센서/컨트롤 루프는 계속 돈다 (수동 펌웨어 업로드 등).
  void connect_hardware();
  void disconnect_hardware();

  [[nodiscard]] opencr_srf::OpenCrBaseHardware& opencr() { return opencr_; }
  [[nodiscard]] lds03_srf::LdsBaseHardware* lidar() { return lidar_; }

  // 시뮬레이터 속도 governor용: 센서/제어가 주기를 놓친 횟수와 SLAM 스캔 지연(시뮬레이션 초).
  [[nodiscard]] std::uint64_t sensor_missed() const;
  [[nodiscard]] bool uses_lidar() const { return lidar_ != nullptr; }
  [[nodiscard]] srf_nav::CostmapNode& local_costmap() { return *local_costmap_; }  // main.cpp 의 주행 정책 controller 가 같이 본다
  [[nodiscard]] std::uint64_t control_missed() const;
  [[nodiscard]] double slam_lag() const;

 private:

  srf_engine::Context& context_;
  opencr_srf::OpenCrBaseHardware& opencr_;
  lds03_srf::LdsBaseHardware* lidar_;
  realsense_srf::RealSenseBaseHardware* camera_;
  EngineOptions options_;
  std::string urdf_;
  std::vector<srf_engine::msgs::Point> robot_footprint_;  // 로봇 모델에서 (robot_body.hpp)

  std::unique_ptr<opencr_srf::EStopNode> e_stop_;
  std::unique_ptr<opencr_srf::OpenCrNode> opencr_node_;  // 하드웨어 드라이버 노드 (장치 + Sensor · Control 을 매니저에 붙인다)
  std::unique_ptr<lds03_srf::Lds03Node> lds_node_;
  std::unique_ptr<realsense_srf::RealSenseNode> realsense_node_;
  std::unique_ptr<RobotStatusNode> status_;
  std::unique_ptr<realsense_srf::DepthProcessorNode> depth_processor_;  // 손목 RealSense 깊이 가공 (realsense-srf, camera/depth/image_rect_raw/process)
  std::unique_ptr<NavCellPlannerNode> nav_cell_planner_;  // 셀·게이트 → 웨이포인트 → navigate_through_poses
  std::unique_ptr<VlaPilotNode> vla_pilot_;  // VLA 집기 (action vla_pick — 정책 pick.vla.enabled 일 때 미션이 부른다)
  std::unique_ptr<MissionManagerNode> mission_manager_;  // 분리수거 미션 (viz 분리수거 탭 명령)
  std::unique_ptr<srf_system_agent::SystemAgentNode> system_agent_;
  std::unique_ptr<srf_control::ControllerManagerNode> controller_manager_;
  std::unique_ptr<srf_localization::EkfNode> ekf_;
  std::unique_ptr<srf_point_cloud_reconstruction::EsdfNode> esdf_;  // 팔 둘레의 3D 지도
  std::unique_ptr<srf_manipulation::MoveItPlannerNode> moveit_planner_;
  std::unique_ptr<srf_manipulation::MoveItExecutorNode> moveit_executor_;
  std::unique_ptr<srf_manipulation::MoveGroupNode> move_group_;

  bool slam_camera_ = false;  // SLAM 이 카메라 점 (재구성 노드의 points) 을 쓴다 — RL_RECYCLING_SLAM_SENSORS
  std::unique_ptr<srf_point_cloud_reconstruction::PointCloudReconstructionNode> reconstruction_;  // 라이다가 없을 때만: 카메라 점 → points (cartographer 입력) · map_surface
  std::unique_ptr<srf_cartographer::CartographerNode> cartographer_;
  std::unique_ptr<srf_map::MapServerNode> map_server_;
  std::unique_ptr<srf_map::MapSaverNode> map_saver_;
  std::unique_ptr<srf_map::MapMarkerNode> map_marker_;
  std::unique_ptr<srf_map::MapCatalogNode> map_catalog_;
  std::unique_ptr<srf_cartographer::MapMergeNode> map_merge_;
  std::unique_ptr<srf_tf::RobotStatePublisherNode> robot_state_;

  std::unique_ptr<srf_nav::CostmapNode> global_costmap_;
  std::unique_ptr<srf_nav::CostmapNode> local_costmap_;
  std::unique_ptr<srf_nav::PlannerServerNode> planner_;
  std::unique_ptr<srf_nav::ControllerServerNode> controller_;
  std::unique_ptr<srf_nav::BehaviorServerNode> behavior_;
  std::unique_ptr<srf_nav::BtNavigatorNode> bt_navigator_;
  std::unique_ptr<srf_nav::FrontierExplorerNode> explorer_;
  std::unique_ptr<srf_mux::TwistMuxNode> mux_;
  std::unique_ptr<srf_engine::nodes::DiagnosticAggregatorNode> diagnostic_aggregator_;
  std::unique_ptr<srf_mux::JointStateMuxNode> joint_mux_;  // 팔 관절 명령: MoveIt (JTC 토픽) · 손 조작 → arm_joint_command
  std::unique_ptr<srf_manipulation::ArmServoNode> arm_servo_;  // 바뀌는 목표를 부드럽게 따라간다 → joint_state_mux (40)
  std::unique_ptr<srf_nav::VelocitySmootherNode> smoother_;
  std::unique_ptr<srf_nav::CollisionMonitorNode> collision_;

  bool started_ = false;
  std::chrono::steady_clock::time_point last_status_{};
};

}  // namespace rl_recycling
