#pragma once
// 복제 로봇: 이 앱의 Simulation (팔로워 하나) 을 srf-twin 의 거울 (LiveTwin) 에 넘긴다
#include <memory>
#include <utility>
#include <vector>

#include "robot_cfg.hpp"
#include "simulation.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_twin/mirror/live.hpp"

namespace physical_ai::twin {

class SimRobot final : public srf_twin::SimRobot {
 public:
  explicit SimRobot(sim::SimulationOptions options) : sim_(std::move(options)) {}
  srf_simulator::Simulator& simulator() override { return sim_.simulator(); }
  srf_engine::Context& context() override { return sim_.follower().app->context(); }
  std::vector<double> arm_position() override { return sim_.follower().body->arm_state().position; }
  void reset_objects() override { sim_.world().place_objects(sim_.options().object); }
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out) override { sim_.world().add_render_instances(out, true); }

 private:
  sim::Simulation sim_;
};

struct TwinOptions {
  srf_engine::net::PeerServer robot;  // 진짜의 App
  sim::RobotPhysics found;            // 맞춘 물리값
  sim::SimulationOptions scene;       // 복제가 사는 판 (scene.hpp)
  RobotConfig config;                 // 복제 App 의 설정 (viz 서버)
  bool camera = true;                 // 복제 (맞춘 뒤) 의 손목 D435
  int port = 0;                       // 복제 (맞춘 뒤) 의 App 을 여는 포트. 0 = 안 연다
};

inline srf_twin::LiveOptions live_options(const TwinOptions& twin) {
  const auto spawn = [twin](bool calibrated, const srf_engine::msgs::Pose2D& start) -> std::unique_ptr<srf_twin::SimRobot> {
    auto options = twin.scene;
    options.with_leader = false, options.noisy = false, options.lidar = false, options.room = true;
    options.status_period = 0.01;
    options.follower_name = "twin";
    options.follower = twin.config;
    options.follower_start = start;
    options.follower_physics = sim::RobotPhysics();
    if (calibrated) {
      options.follower_physics = twin.found;
      options.network = twin.port > 0, options.wrist_camera = options.network && twin.camera, options.remote_commands = false;
      options.port = twin.port - 1;  // Simulation 은 팔로워를 +1 에 연다
    }
    return std::make_unique<SimRobot>(std::move(options));
  };
  return {.connect = [robot = twin.robot, own = twin.config.app] { return make_leader_link(robot, nullptr, own, robot.public_key.empty() ? std::nullopt : std::optional<bool>(true)); }, .spawn = spawn, .start = twin.scene.follower_start.value(), .arm_joints = kArmJoints, .wheel_joints = kWheelJoints, .gripper_joints = kGripperJoints,
          .fingertip = fingertip(), .lidar = kLidar, .reading_period = kReadingPeriod};
}

}  // namespace physical_ai::twin
