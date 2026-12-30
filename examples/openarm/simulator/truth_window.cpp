#include "simulator/truth_window.hpp"

#include <chrono>
#include <mutex>
#include <utility>
#include <vector>

#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/runner.hpp"

namespace openarm::simulator {

TruthWindow::TruthWindow(srf_simulator::Simulator& simulator, srf_engine::Context& context, const srf_simulator::robots::ArmRobot& robot, const srf_simulator::ObjectConfig& look)
    : node_(context, "sim_ui"), mesh_(look.urdf, look.packages), window_(scene_, simulator.snapshots(), node_, "cmd_vel_teleop", nullptr, [&simulator](double speed) { simulator.runner().set_speed(speed); }, 1.0) {
  simulator.runner().add_listener([this, &robot](srf_simulator::World& world) {  // 시뮬레이션 스레드
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (wall < scene_.next_wall) return;
    scene_.next_wall = wall + 1.0 / 60.0;
    std::vector<srf_simulator::render::Instance> instances;
    srf_simulator::render::add_basic_world_instances(world, instances);
    mesh_.add_instances(robot, robot.joint_positions(), instances);
    const std::lock_guard<std::mutex> lock(scene_.mutex);
    scene_.instances = std::move(instances);
  });
  window_.setWindowTitle(QStringLiteral("openarm simulator (truth)"));
  window_.setAttribute(Qt::WA_ShowWithoutActivating);
  window_.set_simulation(&simulator.host());
  window_.resize(1200, 800);
}

void TruthWindow::show() { window_.show(); }

}  // namespace openarm::simulator
