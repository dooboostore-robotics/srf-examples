#include "engine.hpp"

#include <map>
#include <stdexcept>
#include <utility>

#include "lds03_srf/lds_device.hpp"
#include "lds03_srf/nodes/lds03_node.hpp"
#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/opencr_device.hpp"
#include "realsense_srf/nodes/realsense_node.hpp"
#include "realsense_srf/realsense_camera.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"
#include "srf_localization/nodes/ekf_node.hpp"
#include "srf_map/nodes/map_catalog_node.hpp"
#include "srf_map/nodes/map_saver_node.hpp"
#include "srf_map/nodes/map_server_node.hpp"
#include "srf_mux/nodes/twist_mux_node.hpp"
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

// 이름 · 값은 multi-control-ws 의 엔진과 같다. 주행 (srf-nav) 은 없다: 몰기는 사람이 한다
Engine::Engine(srf_engine::Context& context, opencr_srf::OpenCrDevice& opencr, lds03_srf::LdsDevice& lidar, realsense_srf::RealSenseCamera* camera, const EngineOptions& o)
    : context_(context), controls_(context) {
  const auto add = [this](std::unique_ptr<srf_engine::Node> node) { nodes_.push_back(std::move(node)); };
  auto opencr_node = std::make_unique<opencr_srf::OpenCrNode>(context, controls_, opencr, "opencr", Params{{"wheel_radius", o.wheel_radius}, {"wheel_separation", o.wheel_separation}, {"imu_topic", std::string("imu")}, {"imu_frame", std::string("imu_link")}});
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
  controls_.set_control_hook([manager = controller_manager.get()](double time, double period) { manager->update(time, period); }, 0.01);
  add(std::move(controller_manager));
  add(std::move(opencr_node));
  add(std::make_unique<srf_localization::EkfNode>(  // 바퀴는 직진 · 회전 속도, IMU 는 회전 속도
      context, "ekf_filter_node",
      Params{{"odom0", std::string("odom")}, {"odom0_config", ekf_config({6, 11})}, {"imu0", std::string("imu")}, {"imu0_config", ekf_config({11})}, {"frequency", 50.0}, {"publish_tf", true}}));
  add(std::make_unique<lds03_srf::Lds03Node>(context, lidar, "lds03", Params{{"topic", std::string("scan")}, {"frame_id", std::string("base_scan")}, {"body_filter", false}}));
  if (camera != nullptr)
    add(std::make_unique<realsense_srf::RealSenseNode>(context, *camera, "realsense", Params{{"color_frame", std::string("camera_rgb_optical_frame")}, {"depth_frame", std::string("camera_rgb_optical_frame")}, {"depth_period", 0.1}, {"pointcloud", true}}));
  add(std::make_unique<srf_mux::TwistMuxNode>(  // 웹 · 창의 텔레옵 → cmd_vel. 0.5 초 끊기면 선다
      context, "twist_mux",
      Params{{"cmd_vel_out", std::string("cmd_vel")}, {"topics", Strings{"teleop"}}, {"teleop.topic", std::string("cmd_vel_teleop")}, {"teleop.priority", std::int64_t{100}}, {"teleop.timeout", 0.5}}));
  add(std::make_unique<srf_tf::RobotStatePublisherNode>(context, "robot_state_publisher", Params{{"robot_description", o.robot_description}}));
  add(std::make_unique<srf_engine::nodes::DiagnosticAggregatorNode>(context));
  add(std::make_unique<srf_cartographer::CartographerNode>(context, "cartographer_node", Params{{"mode", std::string("mapping")}, {"scan_topic", std::string("scan")}, {"points_topic", std::string()}}));  // map → odom
  add(std::make_unique<srf_map::MapServerNode>(context, "map_server", Params{{"maps_directory", o.maps_directory}}));
  add(std::make_unique<srf_map::MapSaverNode>(context, "map_saver", Params{{"maps_directory", o.maps_directory}}));
  add(std::make_unique<srf_map::MapCatalogNode>(context, "map_catalog", Params{{"maps_directory", o.maps_directory}, {"map_marker", std::string()}}));
}

Engine::~Engine() {
  stop();
  while (!nodes_.empty()) nodes_.pop_back();  // 만든 차례의 반대로
}

void Engine::start() {
  (void)context_.sensors().start();  // 장치 하나가 없어도 (카메라를 뺐다) 나머지는 돈다: diagnostics 가 말한다
  if (!controls_.start()) throw std::runtime_error("제어 루프를 시작하지 못했다");
  started_ = true;
}

void Engine::stop() {
  if (!started_) return;
  started_ = false;
  controls_.stop();
  context_.sensors().stop();
}

}  // namespace twin_test
