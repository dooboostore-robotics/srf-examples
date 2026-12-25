#pragma once

// multi-control ws 의 엔진 (recycling-ws 의 Engine 과 같은 짜임): 밖에서 하드웨어 장치를 넣어 주면 드라이버 노드와 로봇 스택을 조립한다.
// 실기든 시뮬레이터든 같은 노드가 돈다 — 시뮬레이터는 대역 장치 (simulator/hardwares/) 를 넣는다.
//   장치   OpenCR (바퀴 · IMU · 팔) → OpenCrNode + controller_manager (joint_state_broadcaster · diff_drive_controller) + EKF (odom → base_footprint)
//          LDS (2D 라이다) → Lds03Node (scan)          RealSense → RealSenseNode (color · depth · 컬러 포인트 클라우드)
//          폰의 IMU (options.phone) → SensorStreamNode · SensorServerNode (imu/data)     라즈베리파이 카메라 → PicamNode (camera/image_raw/compressed)
//          없는 장치는 nullptr (드론: OpenCR · LDS 없음 — odom TF 는 비행 컨트롤러가 낸다)
//   스택   twist_mux (cmd_vel_teleop · cmd_vel_nav → cmd_vel_mux) → velocity_smoother (→ collision_monitor, 2D 라이다가 있으면) → cmd_vel · diagnostic_aggregator · robot_state_publisher · point_cloud_reconstruction (카메라 클라우드 → points · map_surface)
//          · cartographer (scan · points → map · map → odom) · map_server · map_saver · map_catalog
//          · 주행 (srf-nav, recycling-ws 와 같은 짜임): global · local costmap · planner_server · controller_server · behavior_server · bt_navigator
#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srf_control/control_manager.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter.hpp"

namespace opencr_srf {
class OpenCrDevice;
}
namespace lds03_srf {
class LdsDevice;
}
namespace realsense_srf {
class RealSenseCamera;
}
namespace picam_srf {
class PicamCamera;
}

namespace multi_control {

struct EngineOptions {
  // 몸에 붙인 폰의 IMU: "iphone" (SensorStream 앱) · "android" (SensorServer 앱), 비면 없다. EKF 에는 아직 안 넣는다 (OpenCR 의 imu 가 들어간다)
  std::string phone;
  std::map<std::string, srf_engine::ParamValue> phone_parameters;  // 그 드라이버 노드의 파라미터 (usbmuxd_socket · host · port …)
  std::array<double, 3> phone_rpy{};                               // 붙인 각도 (rad, base_footprint 에서) → 고정 TF phone_link
  std::map<std::string, srf_engine::ParamValue> picam_parameters;
  std::string robot_description;  // URDF 본문
  std::string maps_directory = "maps";
  double wheel_radius = 0.033;
  double wheel_separation = 0.288;
  std::string scan_topic = "scan";
  std::string scan_frame = "base_scan";
  std::string imu_topic = "imu";
  std::string imu_frame = "imu_link";
  std::string camera_color_topic = "camera/color/image_raw";
  std::string camera_depth_topic = "camera/depth/image_rect_raw";
  std::string camera_points_topic = "camera/depth/color/points";  // RealSenseNode 가 depth + color 로 만든다 → 재구성 노드의 입력
  std::string camera_color_frame = "camera_rgb_optical_frame";
  std::string camera_depth_frame = "camera_rgb_optical_frame";    // depth 가 color 에 맞춰져 있으면 같은 프레임
  std::string gripper_mask;  // 손목 카메라에 비친 자기 그리퍼 자리 (파일). "" = 카메라에 그리퍼가 없다
  double camera_color_hfov_deg = 70.36;  // 실기 D435 기본. 시뮬레이터는 렌더 화각을 넣는다
  double camera_depth_hfov_deg = 89.90;
  double camera_depth_vfov_deg = 58.63;
  double camera_depth_period = 0.1;
  // cartographer 의 클라우드 입력 (재구성 노드의 points, 또는 3D 라이다의 클라우드). "" = 안 쓴다. 2D 라이다 입력 (scan) 은 LDS 가 있으면 켜진다
  std::string points_topic = srf_engine::POINTS_TOPIC_NAME;
  double clear_miss_min_deg = -15.0, clear_miss_max_deg = 15.0, clear_miss_ring_deg = 2.0;  // 그 라이다의 위아래 화각 · 줄 간격
  double clear_miss_range = 0.0;  // 그 라이다가 아무것도 안 맞은 방향은 이 거리까지 비었다 (0 = 안 본다)
  std::string clear_cloud_topic;  // 360° 3D 라이다가 있으면 그 토픽: 3D 지도에서 옮겨진 물체 자국을 카메라가 안 보는 쪽에서도 지운다
  // 3D → 2D: 클라우드의 점 중 이 높이 구간 (바닥에서, m) 만 2D 지도의 장애물이 된다 (nvblox 의 esdf slice min · max height 자리).
  // 아래는 바닥 · 낮은 턱을, 위는 로봇이 밑으로 지나가는 것 (천장 · 문틀) 을 잘라낸다. 켠 뒤에도 cartographer_node 의 파라미터로 바꾼다
  double surface_voxel_size = 0.02;  // 3D 지도 (point-cloud-reconstruction) 의 칸 (m) — 넓은 곳은 크게
  double points_min_height = 0.05;
  double points_max_height = 0.50;
  // 2D 지도를 만드는 점에서 제 몸을 빼는 값 (srf-cartographer 의 파라미터 그대로). 기본 = 안 거른다
  std::string points_exclude_boxes;          // "프레임:x,y,z,길이,폭,높이;…"
  double points_self_filter_padding = 0.0;   // URDF 충돌 모양 둘레 (m)
  double points_min_range = 0.0;             // 카메라에서 이보다 가까운 점은 버린다 (m)
  double points_max_range = 0.0;             // 카메라에서 이보다 먼 점은 버린다 (m, 0 = 상한 없음)
  double points_floor_slope = 0.0;           // 1 m 멀어질 때마다 바닥 여유 (m)
  // 드론: 주행을 3D 로 — costmap 높이 층 (map_surface), 2D 목표는 지금 높이로, 고도 (linear.z) · 옆 이동 (linear.y). base 는 base_link (base_footprint 는 바닥에 내린 자리)
  bool flies = false;
};

class Engine {
 public:
  Engine(srf_engine::Context& context, opencr_srf::OpenCrDevice* opencr, lds03_srf::LdsDevice* lidar, const EngineOptions& options,
         realsense_srf::RealSenseCamera* camera = nullptr, picam_srf::PicamCamera* picam = nullptr);
  ~Engine();

  bool start();  // 센서 · 제어 매니저를 돌린다 (드라이버 노드가 장치를 읽고 쓰기 시작한다)
  void stop();

 private:
  srf_engine::Context& context_;
  srf_control::ControlManager controls_;  // 노드보다 먼저 만든다 (노드가 소멸할 때 떼어 낸다)
  opencr_srf::OpenCrDevice* opencr_;
  lds03_srf::LdsDevice* lidar_;
  realsense_srf::RealSenseCamera* camera_;
  std::vector<std::unique_ptr<srf_engine::Node>> nodes_;
  bool started_ = false;
};

}  // namespace multi_control
