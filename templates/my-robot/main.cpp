// my_robot: a driver node (with a stand-in device), a library node and a node of your own,
// listening on port 9000 so viewers and the srf command can attach.
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <map>
#include <memory>
#include <numbers>
#include <string>
#include <thread>
#include <vector>

#include "lds03_srf/nodes/lds03_node.hpp"
#include "lds03_srf/lds_device.hpp"
#include "srf_engine/app.hpp"
#include "srf_nav/nodes/velocity_smoother_node.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {

// Stand-in for the LDS-03 lidar: a round wall 1.5 m away. On the robot, hand the node
// std::make_unique<lds03_srf::Lds03Device>("") instead (include "lds03_srf/lds03_device.hpp").
class StandInLidar final : public lds03_srf::LdsDevice {
 public:
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  std::optional<srf_engine::msgs::LaserScan> take_scan(double stamp) override {
    srf_engine::msgs::LaserScan scan;
    scan.header.stamp = stamp;
    scan.angle_increment = 2.0 * std::numbers::pi / 360.0;
    scan.angle_max = 2.0 * std::numbers::pi - scan.angle_increment;
    scan.range_min = 0.12;
    scan.range_max = 3.5;
    scan.ranges.assign(360, 1.5F);
    ++scans_;
    return scan;
  }
  [[nodiscard]] std::uint64_t scans() const override { return scans_; }
  [[nodiscard]] std::uint64_t bad_packets() const override { return 0; }
  [[nodiscard]] double scan_age() const override { return 0.0; }
  [[nodiscard]] const std::string& port() const override { return port_; }

 private:
  std::uint64_t scans_ = 0;
  std::string port_ = "stand-in";
};

// Your own node: a pretend wheel base. It drives from cmd_vel and publishes where it is
// (odom topic + odom → base_footprint TF) 20 times a second.
class BaseNode final : public srf_engine::Node {
 public:
  explicit BaseNode(srf_engine::Context& context) : Node(context, "base"), tf_(*this), static_tf_(*this) {
    static_tf_.send_transform({{now(), "base_footprint"}, "base_scan", {{0.0, 0.0, 0.17}, {}}});
    cmd_vel_ = subscribe<srf_engine::msgs::Twist>("cmd_vel", [this](const srf_engine::msgs::Twist& twist) { command_ = twist; },
                                           srf_engine::QOS_COMMAND);
    odom_ = create_publisher<srf_engine::msgs::Odometry>("odom");
    timer_ = create_timer(0.05, [this] { step(0.05); });
  }

 private:
  void step(double dt) {
    yaw_ += command_.angular.z * dt;
    x_ += command_.linear.x * std::cos(yaw_) * dt;
    y_ += command_.linear.x * std::sin(yaw_) * dt;
    const srf_engine::msgs::Quaternion q{0.0, 0.0, std::sin(yaw_ / 2.0), std::cos(yaw_ / 2.0)};
    tf_.send_transform({{now(), "odom"}, "base_footprint", {{x_, y_, 0.0}, q}});
    srf_engine::msgs::Odometry odom;
    odom.header = {now(), "odom"};
    odom.child_frame_id = "base_footprint";
    odom.pose.pose = {{x_, y_, 0.0}, q};
    odom.twist.twist = command_;
    odom_.publish(odom);
  }

  srf_tf::TransformBroadcaster tf_;
  srf_tf::StaticTransformBroadcaster static_tf_;
  srf_engine::Subscription<srf_engine::msgs::Twist> cmd_vel_;
  srf_engine::Publisher<srf_engine::msgs::Odometry> odom_;
  srf_engine::Timer timer_;
  srf_engine::msgs::Twist command_;  // callbacks of one node never run at the same time: no lock needed
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
};

std::atomic<bool> running{true};

}  // namespace

int main() {
  std::signal(SIGINT, [](int) { running = false; });
  std::signal(SIGTERM, [](int) { running = false; });

  StandInLidar lidar;  // declared before the app: the lidar node borrows it

  srf_engine::net::PeerNetworkOptions network;
  network.name = "my_robot";
  network.host = "0.0.0.0";  // listen here for viewers and the srf command
  network.port = 9000;
  network.security = false;  // the default: anyone on this network may attach and send commands. true: only the Apps in network.clients, with keys

  srf_engine::App app(
      [&lidar](srf_engine::Context& context) {
        std::vector<std::unique_ptr<srf_engine::Node>> nodes;
        // driver (lds03-srf): publishes `scan`
        nodes.push_back(std::make_unique<lds03_srf::Lds03Node>(context, lidar));
        // library node (srf-nav): the viewer's teleop (cmd_vel_teleop) → acceleration limits → cmd_vel
        nodes.push_back(std::make_unique<srf_nav::VelocitySmootherNode>(
            context, "velocity_smoother",
            std::map<std::string, srf_engine::ParamValue>{{"cmd_vel_in_topic", std::string("cmd_vel_teleop")},
                                                   {"cmd_vel_out_topic", std::string("cmd_vel")}}));
        // your node
        nodes.push_back(std::make_unique<BaseNode>(context));
        return nodes;
      },
      network);
  if (!app.context().sensors().start()) {  // run the sensor loops (the lidar) once all nodes exist
    std::fprintf(stderr, "my_robot: a sensor failed to start\n");
    return 1;
  }

  std::printf("my_robot: listening on port 9000 — Ctrl-C to stop\n");
  std::fflush(stdout);
  while (running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}  // destroying app stops the nodes, timers and the network
