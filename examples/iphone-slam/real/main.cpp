// 아이폰 하나만으로 SLAM: USB 로 꽂은 아이폰 (SensorStream 앱) 의 깊이 영상 → 점 구름 → ICP odom → 3D 재구성 → cartographer 지도.
//   examples/rgbd-slam 의 실기 구성에서 RealSense 자리를 폰으로 바꾼 것. 노드 설정은 configs/app.yaml 이 가리키는 <노드 이름>.yaml
//   사용: iphone_slam [--config configs/app.yaml] [--port 9000] [--maps DIR] [--no-slam]     (./run-real.sh 가 웹 Viz 와 함께 띄운다)
#include <pthread.h>

#include <csignal>
#include <cstdint>
#include <cstdio>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "iphone_srf/nodes/rgbd/rgbd_node.hpp"
#include "iphone_srf/nodes/sensor_stream/sensor_stream_node.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_cartographer/nodes/map_merge_node.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/nodes/diagnostic_aggregator_node.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_localization/nodes/icp_odometry_node.hpp"
#include "srf_map/codecs.hpp"
#include "srf_map/nodes/map_catalog_node.hpp"
#include "srf_map/nodes/map_marker_node.hpp"
#include "srf_map/nodes/map_saver_node.hpp"
#include "srf_map/nodes/map_server_node.hpp"
#include "srf_point_cloud/nodes/depth_to_point_cloud_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/gaussian_splatting_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
using Params = std::map<std::string, srf_engine::ParamValue>;

// 폰을 든 자세 (configs/phone_mount.yaml): base_link → 폰의 깊이 카메라 · IMU
class MountNode final : public srf_engine::Node {
 public:
  MountNode(srf_engine::Context& context, Params parameters) : Node(context, "phone_mount", std::move(parameters)), tf_(*this) {
    std::vector<srf_engine::msgs::TransformStamped> mounts;
    for (const std::string sensor : {"camera", "imu"}) {
      const auto angle = [&](const char* axis) { return declare_parameter<double>(sensor + "." + axis, 0.0).value(); };
      auto& mount = mounts.emplace_back();
      mount.header.frame_id = "base_link";
      mount.child_frame_id = declare_parameter<std::string>(sensor + ".frame", sensor + "_link").value();
      const double roll = angle("roll"), pitch = angle("pitch"), yaw = angle("yaw");
      mount.transform.rotation = srf_engine::math::from_rpy(roll, pitch, yaw);
    }
    tf_.send_transform(mounts);
  }

 private:
  srf_tf::StaticTransformBroadcaster tf_;
};
}  // namespace

int main(int argc, char** argv) {
  using namespace srf_engine;
  const Args args(argc, argv);
  sigset_t stop_signals;
  sigemptyset(&stop_signals);
  sigaddset(&stop_signals, SIGINT);
  sigaddset(&stop_signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);  // 스레드를 만들기 전에 막아 둔다: 아래 sigwait 가 받는다

  const std::string maps = args.get("--maps", "artifacts/maps");
  Context::Options options;
  options.name = "iphone_slam";
  options.network.name = options.name;
  options.executor_threads = 6;             // 구름 · ICP · 지도가 한 줄로 서지 않게 (rgbd-slam 실기와 같다)
  options.network.compression_level = 0;    // 같은 PC 의 Viz 로만 간다
  options.network.host = "127.0.0.1";       // 집 · 사무실 영상이라 이 PC 밖으로 열지 않는다
  options.network.port = static_cast<std::uint16_t>(args.get("--port", 9000));
  srf_map::register_codecs();  // 지도 서비스를 Viz 가 부른다

  std::unique_ptr<App> app;
  try {
    const auto config = AppConfig::load(args.get("--config", "configs/app.yaml"));
    config.add_network(options.network);
    app = std::make_unique<App>([&](Context& context) {
      const auto parameters = [&config](const std::string& node) {  // app.yaml 의 configs.<노드 이름>
        const auto values = config.config(node);
        if (!values) throw std::runtime_error("app.yaml 의 configs 에 " + node + " 가 없다");
        return to_parameters(*values);
      };
      std::vector<std::unique_ptr<Node>> nodes;
      const auto add = [&nodes](std::unique_ptr<Node> node) { nodes.push_back(std::move(node)); };
      add(std::make_unique<nodes::DiagnosticAggregatorNode>(context));
      if (const auto phones = config.config("phones")) {  // 폰 여럿 (configs/two_phones.yaml): 보기만 한다
        // shortcut: SLAM 은 폰 하나로만. 둘을 함께 쓰려면 폰 사이의 자세가 있어야 한다
        for (const auto& [prefix, own] : phones->as_object()) {
          Params phone = parameters("sensor_stream");
          for (auto& [key, value] : to_parameters(own)) phone[key] = value;
          phone["prefix"] = prefix;
          add(std::make_unique<iphone_srf::SensorStreamNode>(context, prefix + "/sensor_stream", std::move(phone)));
        }
        return nodes;
      }
      add(std::make_unique<MountNode>(context, parameters("phone_mount")));
      add(std::make_unique<iphone_srf::RgbdNode>(context, "rgbd", parameters("rgbd")));
      add(std::make_unique<srf_point_cloud::DepthToPointCloudNode>(context, "depth_to_point_cloud", parameters("depth_to_point_cloud")));
      if (!args.flag("--no-slam")) {
        add(std::make_unique<srf_localization::IcpOdometryNode>(context, "icp_odometry", parameters("icp_odometry")));
        add(std::make_unique<srf_point_cloud_reconstruction::PointCloudReconstructionNode>(context, "point_cloud_reconstruction", parameters("point_cloud_reconstruction")));
        add(std::make_unique<srf_point_cloud_reconstruction::GaussianSplattingNode>(context, "gaussian_splatting", parameters("gaussian_splatting")));
        add(std::make_unique<srf_cartographer::CartographerNode>(context, "cartographer_node", parameters("cartographer_node")));
      }
      add(std::make_unique<srf_map::MapServerNode>(context, "map_server", Params{{"maps_directory", maps}}));
      add(std::make_unique<srf_map::MapSaverNode>(context, "map_saver", Params{{"maps_directory", maps}, {"splats_save_service", std::string(args.flag("--no-slam") ? "" : "gaussian_splatting/save")}}));
      add(std::make_unique<srf_map::MapMarkerNode>(context, "map_marker"));
      Params catalog = parameters("map_catalog");
      catalog["maps_directory"] = maps;
      add(std::make_unique<srf_map::MapCatalogNode>(context, "map_catalog", std::move(catalog)));
      add(std::make_unique<srf_cartographer::MapMergeNode>(context, "map_merge", Params{{"maps_directory", maps}}));
      add(std::make_unique<iphone_srf::SensorStreamNode>(context, "sensor_stream", parameters("sensor_stream")));
      return nodes;
    }, options);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[iphone_slam] %s\n", error.what());
    return 1;
  }

  std::printf("[iphone_slam] 아이폰을 기다린다: SensorStream → Settings › Network (configs/sensor_stream.yaml 의 connection 과 같게) → IMU · RGB 와 Point Cloud (색 있는 지도) 또는 Depth 켜기 → Start Streaming\n");
  std::fflush(stdout);
  int signal = 0;
  sigwait(&stop_signals, &signal);
  return 0;
}
