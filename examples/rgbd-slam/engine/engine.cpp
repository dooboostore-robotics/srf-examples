#include "engine.hpp"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <stdexcept>

#include "realsense_srf/nodes/realsense_node.hpp"
#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_cartographer/nodes/map_merge_node.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_engine/device/device_manager.hpp"
#include "srf_map/codecs.hpp"
#include "srf_map/nodes/map_catalog_node.hpp"
#include "srf_map/nodes/map_marker_node.hpp"
#include "srf_map/nodes/map_saver_node.hpp"
#include "srf_map/nodes/map_server_node.hpp"
#include "srf_mux/nodes/twist_mux_node.hpp"
#include "srf_nav/nodes/velocity_smoother_node.hpp"
#include "srf_localization/nodes/icp_odometry_node.hpp"
#include "srf_localization/nodes/visual_odometry_node.hpp"
#include "srf_point_cloud/nodes/point_cloud_merge_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/gaussian_splatting_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"
#include "srf_tf/tf_topics.hpp"

namespace rgbd_slam {

namespace {
using Params = std::map<std::string, srf_engine::ParamValue>;

// base_footprint → base_link: 높이 (고정). odom → base_footprint 는 바퀴 odom 이 밖에서 낸다 (터틀봇). SLAM 을 안 띄운 동안 (카메라만 볼 때) 의 손 몸도.
//   손에 든 몸의 SLAM 중에는 icp_odometry 가 둘 다 낸다: 숙이거나 들면 base_link 가 기울고 발밑 (base_footprint) 은 그대로다 (REP 120)
class HeightNode final : public srf_engine::Node {
 public:
  // no_map: 지도를 만들지 않는 몸 (색 영상만의 odom) — map 은 odom 과 같은 자리다 (화면이 map 을 본다)
  HeightNode(srf_engine::Context& context, double height, bool no_map) : Node(context, "held_odom"), tf_(*this) {
    srf_engine::msgs::TransformStamped up;
    up.header.frame_id = "base_footprint";
    up.child_frame_id = "base_link";
    up.transform.translation = {0.0, 0.0, height};
    up.transform.rotation = {0.0, 0.0, 0.0, 1.0};
    tf_.send_transform(up);
    if (!no_map) return;
    srf_engine::msgs::TransformStamped same;
    same.header.frame_id = "map";
    same.child_frame_id = "odom";
    same.transform.rotation = {0.0, 0.0, 0.0, 1.0};
    tf_.send_transform(same);
  }

 private:
  srf_tf::StaticTransformBroadcaster tf_;
};

// icp_odometry 가 돌다가 바닥을 보고 odom 을 세우면 (level_to_floor) 그때까지 쌓은 2D · 3D 지도는 기울어 있다 → 쉬었다가 (idle: cartographer · 재구성이 비운다)
//   새로 시작 (mapping). 바로 이어 켜지 않는다: 세우기 전에 찍은 구름이 아직 돌고 있으면 새 지도에 기운 채로 들어간다
class MapRestartNode final : public srf_engine::Node {
 public:
  explicit MapRestartNode(srf_engine::Context& context) : Node(context, "map_restart") {
    using namespace srf_engine;
    subscribe<msgs::String>("slam_status", [this](const msgs::String& m) { mapping_ = m.data == "mapping"; }, QOS_LATCHED);
    subscribe<msgs::PoseStamped>("icp_odometry/leveled", [this](const msgs::PoseStamped&) {
      if (mapping_) set_mode("idle"), pause_ = 5;  // 불러온 지도에서 위치만 잡는 중 · 쉬는 중이면 버릴 지도가 없다
    });
    create_timer(0.1, [this] {
      if (pause_ > 0 && --pause_ == 0) set_mode("mapping");
    });
  }
  ~MapRestartNode() override { shutdown(); }

 private:
  void set_mode(const std::string& mode) {
    if (!call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("map_catalog/set_slam_mode", srf_engine::msgs::String{mode}).data)
      logger().warn("SLAM mode %s 로 못 바꿨다", mode.c_str());
  }
  std::atomic<bool> mapping_{false};
  std::atomic<int> pause_{0};  // × 0.1 s
};
}  // namespace

Engine::Engine(srf_engine::Context& context, const EngineOptions& o, std::vector<realsense_srf::RealSenseBaseHardware*> cameras) : context_(context), cameras_(std::move(cameras)) {
  if (o.drivers && !o.cameras.empty() && o.cameras.size() != cameras_.size()) throw std::invalid_argument("rgbd_slam::Engine: options.cameras 와 장치 수가 다르다");
  srf_map::register_codecs();  // 지도 서비스를 다른 프로세스 (Viz) 가 부른다
  const auto add = [this](std::unique_ptr<srf_engine::Node> node) { nodes_.push_back(std::move(node)); };

  if (o.odometry != "icp" && o.odometry != "rgb" && o.odometry != "rgb-imu") throw std::invalid_argument("rgbd_slam::Engine: odometry 는 icp · rgb · rgb-imu 중 하나다: " + o.odometry);
  const bool visual_only = o.slam && o.odometry != "icp";
  if (visual_only && (o.wheel_odom || o.lidar || !o.cameras.empty())) throw std::invalid_argument("rgbd_slam::Engine: odometry rgb · rgb-imu 는 손에 든 카메라 하나에서만 쓴다");
  if (o.splats && (o.wheel_odom || o.lidar || !o.cameras.empty() || o.odometry != "icp")) throw std::invalid_argument("rgbd_slam::Engine: splats 는 손에 든 카메라 하나 · odometry icp 에서만 쓴다");
  const bool icp = o.slam && !o.wheel_odom && !visual_only;  // 손에 든 것: 바퀴 · IMU 가 없다 — 카메라 점구름으로 odom
  if (!icp) add(std::make_unique<HeightNode>(context, o.hold_height, visual_only));
  if (visual_only) {
    std::string info = o.camera_color_topic;  // image_transport 의 관례: 영상 옆의 camera_info
    info.replace(info.rfind('/') + 1, std::string::npos, "camera_info");
    add(std::make_unique<srf_localization::VisualOdometryNode>(
        context, "visual_odometry", Params{{"image_topic", o.camera_color_topic}, {"camera_info_topic", info}, {"base_frame", std::string("base_footprint")}, {"enable_imu_fusion", o.odometry == "rgb-imu"},
                                            {"points_topic", std::string(srf_engine::MAP_SURFACE_TOPIC_NAME)}}));  // 3D 재구성이 없는 자리에 특징점 지도: 화면 (web · Qt 의 3D 지도) 이 그대로 그린다
  }
  if (icp) {
    add(std::make_unique<srf_localization::IcpOdometryNode>(
        context, "icp_odometry", Params{{"points_topic", o.camera_points_topic}, {"base_frame", std::string("base_link")},
                                        {"footprint_frame", std::string("base_footprint")}, {"start_height", o.hold_height}}));
    add(std::make_unique<MapRestartNode>(context));
  }
  if (o.cameras.empty() && !cameras_.empty()) {
    add(std::make_unique<realsense_srf::RealSenseNode>(
        context, *cameras_[0], "realsense",
        Params{{"color_topic", o.camera_color_topic}, {"depth_topic", o.camera_depth_topic}, {"color_frame", o.camera_color_frame}, {"depth_frame", o.camera_depth_frame},
               {"depth_period", o.camera_depth_period}, {"pointcloud", true}, {"pointcloud_topic", o.camera_points_topic},
               {"color_hfov_deg", o.camera_color_hfov_deg}, {"depth_hfov_deg", o.camera_depth_hfov_deg}, {"depth_vfov_deg", o.camera_depth_vfov_deg}}));
  }
  // 카메라 여럿: 카메라마다 RealSenseNode (camera_name) → point_cloud_merge 가 base_link 로 합쳐 camera_points_topic 하나로
  std::vector<std::string> camera_clouds;
  for (std::size_t i = 0; i < o.cameras.size(); ++i) {
    const std::string& name = o.cameras[i];
    camera_clouds.push_back(name + "/depth/color/points");
    if (o.drivers)
      add(std::make_unique<realsense_srf::RealSenseNode>(
        context, *cameras_[i], name,
        Params{{"camera_name", name}, {"color_frame", name + "_color_optical_frame"}, {"depth_frame", name + "_color_optical_frame"},
               {"depth_period", o.camera_depth_period}, {"pointcloud", true},
               {"color_hfov_deg", o.camera_color_hfov_deg}, {"depth_hfov_deg", o.camera_depth_hfov_deg}, {"depth_vfov_deg", o.camera_depth_vfov_deg}}));
  }
  if (o.slam && !camera_clouds.empty()) {
    add(std::make_unique<srf_point_cloud::PointCloudMergeNode>(
        context, "point_cloud_merge",
        Params{{"input_topics", camera_clouds}, {"output_topic", o.camera_points_topic}, {"output_frame", std::string("base_link")},
               {"fixed_frame", o.merge_fixed_frame}, {"timeout_sec", 0.1}, {"add_viewpoint", true}}));
  }
  add(std::make_unique<srf_engine::nodes::DiagnosticAggregatorNode>(context));  // diagnostics → diagnostics_agg (Viz 의 Diagnostics 탭)
  // 시뮬레이터의 몸을 키보드 · Viz 텔레옵으로 움직일 때: cmd_vel_teleop → twist_mux → velocity_smoother → cmd_vel (실기에서는 받는 쪽이 없다)
  add(std::make_unique<srf_mux::TwistMuxNode>(
      context, "twist_mux",
      Params{{"cmd_vel_out", std::string("cmd_vel_mux")}, {"topics", std::vector<std::string>{"teleop"}},
             {"teleop.topic", std::string("cmd_vel_teleop")}, {"teleop.priority", std::int64_t{100}}, {"teleop.timeout", 0.5}}));
  add(std::make_unique<srf_nav::VelocitySmootherNode>(
      context, "velocity_smoother",
      Params{{"cmd_vel_in_topic", std::string("cmd_vel_mux")}, {"cmd_vel_out_topic", std::string("cmd_vel")}, {"max_linear_accel", 1.0}, {"max_angular_accel", 2.0},
             {"max_linear_speed", 1.0}, {"max_angular_speed", 1.5}, {"max_linear_speed_y", 1.0}, {"max_linear_speed_z", 0.5}, {"max_linear_accel_z", 1.0},
             {"frequency", 100.0}, {"input_timeout", 0.5}}));
  add(std::make_unique<srf_tf::RobotStatePublisherNode>(context, "robot_state_publisher", Params{{"robot_description", o.robot_description}}));
  // shortcut: 3D 라이다 (lidar) 는 재구성 (TSDF) 을 안 띄운다 — TsdfMap::integrate 는 카메라처럼 z 앞 (화각 180° 아래) 만 넣는다. 360° 를 면마다 나눠 쌓게 되면 (clear_360 처럼) 넣는다
  if (o.slam && !o.lidar && !visual_only)
    add(std::make_unique<srf_point_cloud_reconstruction::PointCloudReconstructionNode>(
      context, "point_cloud_reconstruction",
      Params{{"device", std::string("auto")}, {"cloud_topic", o.camera_points_topic}, {"slam_status_topic", std::string("slam_status")}, {"clear_range_m", 10.0},
             {"occluded_clear_m", 0.0},
             // shortcut: map_surface 는 지도 전체가 메시지 하나 (점마다 16 바이트) 라 4 MiB (약 26 만 점) 를 넘으면 연결이 끊긴다 — 넓은 곳은 칸을 크게 (제대로는 조각으로)
             {"voxel_size", o.surface_voxel_size}, {"truncation", std::max(0.04, 3.0 * o.surface_voxel_size)}}));
  if (o.slam && o.splats)
    add(std::make_unique<srf_point_cloud_reconstruction::GaussianSplattingNode>(
        context, "gaussian_splatting", Params{{"color_topic", o.camera_color_topic}, {"depth_topic", o.camera_depth_topic}, {"slam_status_topic", std::string("slam_status")}}));
  // SLAM: 2D 라이다가 없다. points (재구성 노드가 내보내는 카메라 클라우드) 를 바닥에 눌러 지도에 맞춘다. 예상 자리 = odom (바퀴 · ICP) 이 움직인 만큼.
  //   3D 라이다는 재구성을 거치지 않고 라이다 구름을 바로 (points-map-surface 의 lidar/points 와 같다)
  Params slam{{"mode", std::string("mapping")}, {"scan_topic", std::string()}, {"points_topic", o.lidar ? o.camera_points_topic : std::string(srf_engine::POINTS_TOPIC_NAME)},
              {"points_min_height", o.points_min_height}, {"points_max_height", o.points_max_height},
              {"linear_search_window", o.linear_search_window}, {"angular_search_window", o.angular_search_window},
              {"matcher.translation_delta_cost_weight", 0.0}, {"matcher.rotation_delta_cost_weight", 0.0},
              {"loop.search_radius", 2.0}, {"loop.min_travel", 6.0},
              {"body_clear_radius", 0.3}};
  if (o.visual && !o.lidar) slam["visual_topic"] = o.cameras.empty() ? o.camera_points_topic : o.cameras[0] + "/depth/color/points";  // 합친 구름은 base_link (광학 프레임이 아니다)
  if (o.slam && !visual_only) add(std::make_unique<srf_cartographer::CartographerNode>(context, "cartographer_node", slam));
  add(std::make_unique<srf_map::MapServerNode>(context, "map_server", Params{{"maps_directory", o.maps_directory}}));
  add(std::make_unique<srf_map::MapSaverNode>(context, "map_saver", Params{{"maps_directory", o.maps_directory}, {"splats_save_service", std::string(o.slam && o.splats ? "gaussian_splatting/save" : "")}}));
  add(std::make_unique<srf_map::MapMarkerNode>(context, "map_marker"));
  add(std::make_unique<srf_map::MapCatalogNode>(
      context, "map_catalog",
      Params{{"maps_directory", o.maps_directory}, {"map_server", std::string("map_server")}, {"map_saver", std::string("map_saver")}, {"list_period", 1.0}}));
  add(std::make_unique<srf_cartographer::MapMergeNode>(context, "map_merge", Params{{"maps_directory", o.maps_directory}}));  // 저장된 지도 여럿 → 새 지도 (Viz 의 지도 합치기). 부를 때만 돈다
}

Engine::~Engine() {
  stop();
  while (!nodes_.empty()) nodes_.pop_back();  // 뒤 (나중에 만든 노드) 부터
}

bool Engine::start() {
  if (started_) return false;
  if (!context_.devices().start()) return false;
  started_ = true;
  for (std::size_t i = 0; i < cameras_.size(); ++i) std::fprintf(stderr, "[rgbd_slam] hardware: camera %zu=%s\n", i, cameras_[i]->is_connected() ? "yes" : "no");
  if (cameras_.empty()) std::fprintf(stderr, "[rgbd_slam] hardware: camera=off\n");
  return true;
}

void Engine::stop() {
  if (!started_) return;
  context_.devices().stop();
  for (auto* camera : cameras_) camera->stop();
  started_ = false;
}

}  // namespace rgbd_slam
