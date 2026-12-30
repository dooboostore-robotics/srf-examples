#pragma once

// object-detector 창의 장면: 로봇이 토픽으로 내는 것 + 3D 재구성 (srf-point-cloud-reconstruction) 이 내는 것을 그린다. 계산은 하지 않는다.
//
//   robot_description (latched)      URDF → 로봇 모양 (메시는 이 PC 의 description 에서, ROS 처럼)
//   joint_states                     관절값
//   TF map → base_footprint          로봇이 믿는 자기 자리 (추정 위치 — 진실이 아니다)
//   map (latched)                    2D 지도 → 바닥에 깐다
//   camera/depth/color/points        지금 들어온 한 장 (RGB 그대로 · 또는 깊이 색) · 그 장이 실제로 덮은 시야 (점들의 방향 범위 · 거리 → 사각뿔)
//   set_mesh (같은 프로세스)          TSDF 표면 메시 (꼭짓점마다 카메라 색) → 색 있는 면 · 이음선 (삼각형 모서리 점, 색 = 바닥에서 높이) — 따로 켜고 끈다
//   map_surface                          TSDF 표면 점 (칸마다 점 하나, 메시 전 모습) — 비교용, 기본 꺼짐
//   point_cloud_reconstruction/objects   바닥 위 물체 마커 → 노란 상자 + 빨간 긴 축 · set_labels 의 글 (종류)
//   point_cloud_reconstruction/floor     칸 (20 cm) 마다 잰 바닥 높이 → 이음선 높이 색의 기준 (파랑 꺼짐 · 초록 바닥 ±1 cm · 노랑 → 빨강 15 cm · 자홍 25 cm)
//   scan                             화면의 라이다
//
// Parameters (defaults): description_topic, joint_states_topic, map_topic "map", cloud_topic "camera/depth/color/points",
//   surface_topic "map_surface", objects_topic "point_cloud_reconstruction/objects", scan_topic "scan",
//   floor_topic "point_cloud_reconstruction/floor", show_mesh true (표면 메시 면 · 카메라 색), show_mesh_height false (같은 면 · 바닥에서 높이 색), show_mesh_edges false (이음선 높이 색),
//   show_surface_points false (표면 점), show_live true (지금 장 RGB), show_depth false (지금 장 깊이 색), show_markers true (3D 상자 · 종류),
//   map_frame "map", base_frame "base_footprint", scan_frame "base_scan", max_range_m 3.0 (지금 장 · 시야), live_period 0.2 (s),
//   scene_period 0.05 (s)
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_point_cloud_reconstruction/tsdf_map.hpp"
#include "srf_simulator/snapshot.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_simulator/scene/shared_scene.hpp"

namespace rl_recycling::sim {

class SceneViewNode final : public srf_engine::Node {
 public:
  struct Stats {
    bool robot = false;  // robot_description 을 받았다
    bool map = false;
    bool pose = false;   // map → base_footprint 가 있다
  };

  // urdf_dir: package:// 메시를 찾는 이 PC 의 URDF 폴더 (<패키지>/urdf)
  SceneViewNode(srf_engine::Context& context, std::string urdf_dir, std::string name = "scene_view",
                std::map<std::string, srf_engine::ParamValue> parameters = {});
  SceneViewNode(const SceneViewNode&) = delete;
  ~SceneViewNode() override { shutdown(); }  // before the members go: a running callback still uses them
  SceneViewNode& operator=(const SceneViewNode&) = delete;

  // 화면이 읽는다: 장면 (srf_simulator::render::Instance) 과 로봇 자리 · 라이다 (SimulatorSnapshot 꼴 — 진실 화면과 같은 뷰를 쓴다)
  [[nodiscard]] srf_simulator::SharedScene& scene() { return scene_; }
  [[nodiscard]] srf_simulator::SnapshotStore& snapshots() { return snapshots_; }
  [[nodiscard]] Stats stats() const;
  // 재구성 노드의 표면 메시 (PointCloudReconstructionNode::set_mesh_listener — 아무 스레드에서)
  void set_mesh(const std::shared_ptr<const srf_point_cloud_reconstruction::TsdfMesh>& mesh);
  // 3D 상자 위에 적을 글 (map 좌표 — 물체 검출기의 종류) — 아무 스레드에서
  void set_labels(std::vector<srf_simulator::SharedScene::Label> labels);

 private:
  void on_robot_description(const srf_engine::msgs::String& message);
  void on_map(const srf_engine::msgs::OccupancyGrid& map);
  void on_cloud(const srf_engine::msgs::PointCloud2& cloud);
  void on_objects(const srf_engine::msgs::MapMarkers& objects);
  void on_floor(const srf_engine::msgs::MapMarkers& cells);
  void on_surface(const srf_engine::msgs::PointCloud2& cloud);
  void update_scene();

  std::string urdf_dir_;
  std::string map_frame_, base_frame_, scan_frame_;
  srf_engine::Parameter<double> max_range_m_, live_period_;
  srf_engine::Parameter<bool> show_mesh_, show_mesh_height_, show_mesh_edges_, show_surface_points_, show_live_, show_depth_, show_markers_;
  srf_tf::Buffer tf_buffer_;
  std::unique_ptr<srf_tf::TransformListener> tf_listener_;

  mutable std::mutex mutex_;  // 아래 전부 (구독 콜백 · 타이머 · 화면 스레드의 stats)
  std::unique_ptr<srf_simulator::render::RobotMesh> robot_mesh_;
  std::map<std::string, double> joints_;
  std::vector<float> scan_ranges_;
  std::vector<srf_simulator::render::Instance> floor_;           // 2D 지도
  std::optional<srf_simulator::render::Instance> surface_mesh_;            // TSDF 표면 메시 (재구성 노드가 낸 것, 카메라 색)
  std::optional<srf_simulator::render::Instance> surface_mesh_height_;     // 같은 메시, 바닥에서 높이 색
  std::shared_ptr<const srf_simulator::render::PointSet> mesh_edges_;      // 그 이음선 (높이 색)
  std::shared_ptr<const srf_simulator::render::PointSet> surface_points_;  // TSDF 표면 점 (비교용)
  std::shared_ptr<const srf_simulator::render::PointSet> live_points_;     // 지금 들어온 한 장 (map 좌표, 픽셀 그대로)
  std::shared_ptr<const srf_simulator::render::PointSet> depth_points_;    // 같은 점, 깊이 색
  std::shared_ptr<const srf_simulator::render::PointSet> fov_points_;      // 그 장이 덮은 시야 (사각뿔 모서리를 점으로)
  std::shared_ptr<const srf_simulator::render::PointSet> object_points_;   // 바닥 위 물체 상자 (모서리를 점으로)
  std::map<std::pair<int, int>, double> floor_z_;           // 재구성이 칸마다 잰 바닥 높이 (칸 번호 → z)
  double floor_cell_ = 0.2;
  std::vector<srf_simulator::SharedScene::Label> labels_;                  // 3D 상자 위 글
  double last_live_ = -1.0;
  Stats stats_;

  srf_simulator::SharedScene scene_;
  srf_simulator::SnapshotStore snapshots_;
  srf_engine::Timer scene_timer_;
  // 마지막: 먼저 소멸해 콜백이 위의 것을 건드리지 못하게
  srf_engine::Subscription<srf_engine::msgs::String> description_subscription_;
  srf_engine::Subscription<srf_engine::msgs::JointState> joints_subscription_;
  srf_engine::Subscription<srf_engine::msgs::OccupancyGrid> map_subscription_;
  srf_engine::Subscription<srf_engine::msgs::PointCloud2> cloud_subscription_, surface_subscription_;
  srf_engine::Subscription<srf_engine::msgs::MapMarkers> objects_subscription_, floor_subscription_;
  srf_engine::Subscription<srf_engine::msgs::LaserScan> scan_subscription_;
};

}  // namespace rl_recycling::sim
