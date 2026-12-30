#pragma once

// rgbd-slam ws 의 엔진: RealSense 하나 (+ 라즈베리파이) 를 손에 들고 걸으며 SLAM 한다 — 바퀴 · IMU · 2D 라이다가 없다.
//   움직임을 알 수 있는 것은 카메라 (색 + depth) 뿐이라 점구름 ICP (srf-localization icp_odometry) 가 odom 이다: odom → base_footprint (바닥의 x · y · yaw) → base_link (높이 · 기울기).
//   cartographer 가 포인트 클라우드 (바닥에 눌러 2D 점으로) 를 지도에 맞춰 map → odom 을 고치고, 시각 오도메트리 (visual_topic) 가 프레임 사이 움직임을 거든다.
//   밖에서 장치를 넣어 주면 드라이버 노드와 스택을 조립한다 — 실기든 시뮬레이터든 같은 노드가 돈다 (시뮬레이터는 대역 장치를 넣는다).
//   스택: RealSenseNode (color · depth · 컬러 포인트 클라우드) · robot_state_publisher · point_cloud_reconstruction (points · map_surface)
//         · cartographer (points · visual → map · map → odom) · map_server · map_saver · map_marker · map_catalog · diagnostics
//         · twist_mux (cmd_vel_teleop → cmd_vel: 시뮬레이터의 몸을 움직일 때만 쓴다. 실기에는 받는 쪽이 없다)
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"

namespace realsense_srf {
class RealSenseBaseHardware;
}

namespace rgbd_slam {

struct EngineOptions {
  std::string robot_description;  // URDF 본문 (base_link → camera_link → camera_rgb_optical_frame)
  std::string maps_directory = "maps";
  std::string camera_color_topic = "camera/color/image_raw";
  std::string camera_depth_topic = "camera/depth/image_rect_raw";
  std::string camera_points_topic = "camera/depth/color/points";  // RealSenseNode 가 depth + color 로 만든다 → 재구성 노드의 입력 · 시각 오도메트리의 입력
  std::string camera_color_frame = "camera_rgb_optical_frame";
  std::string camera_depth_frame = "camera_rgb_optical_frame";
  double camera_color_hfov_deg = 70.36;  // 실기 D435 공장 보정값 (640×360). 시뮬레이터는 렌더 화각을 넣는다 — 틀리면 구름이 찌그러져 제자리 회전에서 ICP 가 무너진다
  double camera_depth_hfov_deg = 89.90;
  double camera_depth_vfov_deg = 58.63;
  double camera_depth_period = 0.1;
  double hold_height = 1.3;           // 손에 든 높이 (바닥에서, m): 시작할 때의 base_footprint → base_link 높이 = 바닥을 알려 주는 값 (SLAM 중 손 몸은 ICP 가 이어서 낸다)
  double surface_voxel_size = 0.05;   // 3D 지도의 칸 (m) — 사무실처럼 넓은 곳은 크게 (map_surface 메시지 하나가 4 MiB 를 넘지 않게)
  double points_min_height = 0.15;    // 바닥에서 이 높이 구간의 점만 2D 지도의 벽이 된다 (바닥 · 천장 제외)
  double points_max_height = 2.0;
  bool visual = true;                 // 시각 오도메트리 (visual_topic) — 끄면 depth 매칭만
  // 예상 자리 (odom: ICP · 바퀴) 둘레를 찾는 창. 손에 든 몸 녹화 재생 (2026-12-22, ICP lego): 0.5 m · 0.5 rad → 0.1 m · 6° 로 7 기록 중 6 기록에서 지도 오차가 줄었다 (office 6.87 → 1.39 m, coworking_handheld2 6.69 → 2.30 m)
  double linear_search_window = 0.1;
  double angular_search_window = 0.1047;
  bool wheel_odom = false;            // 바퀴 달린 몸 (터틀봇): odom → base_footprint 는 밖 (시뮬레이터 · 실기 OpenCR) 이 낸다 — 엔진은 base_footprint → base_link (고정) 만
  // 카메라 둘 이상 (turtlebot2 · handheld2): realsense2_camera 의 camera_name 마다 RealSenseNode 하나 — 토픽 "<이름>/depth/color/points" …, 프레임
  //   "<이름>_color_optical_frame" (color · depth 같은 자리). point_cloud_merge 가 base_link 로 합쳐 camera_points_topic 에 낸다 (재구성 · ICP 의 입력).
  //   시각 오도메트리는 첫 카메라의 구름 (광학 프레임 — 합친 구름은 base_link 라 못 쓴다). 비면 카메라 하나 (위 camera_* 그대로)
  std::vector<std::string> cameras;
  std::string merge_fixed_frame = "odom";  // 합칠 때 움직임 보정 기준 ("" = 끔: odom 이 그 합친 구름에서 나오는 몸 — ICP, 카메라를 같은 순간에 찍는다)
  bool drivers = true;  // false: 장치 · RealSenseNode 없이 — 카메라 구름은 밖에서 온다 (rgbd_slam_replay 가 기록을 낸다)
  bool lidar = false;   // camera_points_topic 이 3D 라이다 구름 (360°, 장치는 밖 — 시뮬레이터 · 실기 드라이버): RealSense · 시각 오도메트리 없이 ICP odom · cartographer 가 그 구름을 바로 쓴다
  // 손에 든 몸의 odom: "icp" (깊이) · "rgb" (색 영상만, 크기 모름) · "rgb-imu" (색 영상 + 폰 IMU, imu/data). rgb · rgb-imu 는 깊이를 쓰지 않는다: 3D 재구성 · cartographer 없이 odom 과 특징점 지도 (map_surface) 만
  std::string odometry = "icp";
  bool splats = false;  // 색 사진으로 스플랫을 배운다 (gaussian_splatting, GPU). 지도를 저장하면 map_saver 가 splats.ply 도 적게 한다. 손에 든 카메라 하나 + ICP 에서만
  bool slam = true;     // false: SLAM 노드 (icp_odometry · point_cloud_merge · 재구성 · cartographer) 없이 — 시뮬레이터 --record 가 원재료만 담는다
};

class Engine {
 public:
  // cameras: 장치 (options.cameras 가 있으면 그 차례 · 그 수, 없으면 하나)
  Engine(srf_engine::Context& context, const EngineOptions& options, std::vector<realsense_srf::RealSenseBaseHardware*> cameras);
  ~Engine();

  bool start();  // 센서를 돌린다 (드라이버 노드가 장치를 읽기 시작한다)
  void stop();
  template <class T>
  [[nodiscard]] T* find() const {  // 만든 노드 중 T 하나 (재생 벤치가 cartographer · 재구성 통계를 읽는다), 없으면 nullptr
    for (const auto& node : nodes_)
      if (auto* found = dynamic_cast<T*>(node.get())) return found;
    return nullptr;
  }

 private:
  srf_engine::Context& context_;
  std::vector<realsense_srf::RealSenseBaseHardware*> cameras_;
  std::vector<std::unique_ptr<srf_engine::Node>> nodes_;
  bool started_ = false;
};

}  // namespace rgbd_slam
