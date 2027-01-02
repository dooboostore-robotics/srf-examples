// 녹화로 만든 지도 (surface.ply) 안을 시뮬 로봇이 다닌다 (창 없이): 정해 둔 길을 돌고, 그림을 남긴다
//   physical_ai_map_world --map DIR [--start X,Y,DEG] [--path FILE] [--runs 5] [--shots DIR]
#include <QImage>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "engine/engine.hpp"
#include "engine/robot_config.hpp"
#include "lds03_srf/simulator/hardware/simulated_lds_hardware.hpp"
#include "opencr_srf/simulator/hardware/simulated_opencr_hardware.hpp"
#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"
#include "world/physical_ai_world.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/render/gpu_renderer.hpp"
#include "srf_simulator/runner.hpp"
#include "srf_simulator/simulator.hpp"
#include "srf_twin/world/map_world.hpp"

using namespace physical_ai;
using srf_twin::MapWorld;
using srf_engine::msgs::Pose2D;
namespace render = srf_simulator::render;

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;
using Path = std::vector<std::array<double, 2>>;

// 지도 하나에 로봇 하나: 실기와 같은 Engine + 시뮬 장치 (simulator/simulation.cpp 의 로봇과 같다)
class MapSimulation {
 public:
  MapSimulation(const std::string& ply, const Pose2D& start, std::uint32_t seed, bool camera) : time_(std::make_shared<srf_engine::SimulatedTimeSource>()), world_(ply), simulator_(std::make_unique<srf_simulator::Simulator>(world_)) {
    srf_engine::Context::Options app;
    app.name = "map_world";
    app.time_source = time_;
    app_ = std::make_unique<srf_engine::App>(nullptr, app);
    body_ = static_cast<sim::HandGuidedTurtleBot*>(world_.add(sim::turtlebot("robot", start, seed)));
    body_->set_manual_arm(false);
    const std::string urdf = read_urdf();
    auto mesh = std::make_shared<render::RobotMesh>(urdf, std::filesystem::path(PHYSICAL_AI_URDF).parent_path().string());
    mesh->hide_link("end_effector_link");  // URDF 표시용 빨간 상자 (실물에는 없다). 카메라는 월드가 그린 로봇도 본다
    world_.add_robot_mesh(*body_, std::move(mesh));
    auto& slot = simulator_->add_robot(*body_, *app_);
    opencr_ = std::make_unique<opencr_srf::simulator::SimulatedOpenCrHardware>(opencr_srf::simulator::SimulatedOpenCrOptions{true, seed, {}});
    simulator_->add_plugin(*opencr_, slot);
    lds03_srf::simulator::SimulatedLdsOptions lds;
    lds.seed = seed;
    lds.blocked_sectors = {{135.0, 204.0}};
    lidar_ = std::make_unique<lds03_srf::simulator::SimulatedLdsHardware>(lds);
    simulator_->add_plugin(*lidar_, slot);
    if (camera) {
      realsense_srf::simulator::SimulatedRealSenseOptions wrist;
      wrist.urdf_path = PHYSICAL_AI_URDF;
      wrist.hidden_links = {"end_effector_link"};
      wrist.seed = seed;
      camera_ = std::make_unique<realsense_srf::simulator::SimulatedRealSenseHardware>(wrist);
      simulator_->add_plugin(*camera_, slot);
    }
    EngineOptions engine;
    engine.robot_description = urdf;
    engine.gripper_mask = std::string(PHYSICAL_AI_GRIPPER_MASKS) + "/sim_realsense_gripper_ignore_mask.json";
    engine.wheel_radius = body_->robot().drive->wheel_radius;
    engine.wheel_separation = body_->robot().drive->wheel_separation;
    engine.start = start;
    engine_ = std::make_unique<Engine>(app_->context(), *opencr_, lidar_.get(), camera_.get(), nullptr, nullptr, engine);
    if (!engine_->start()) throw std::runtime_error("엔진을 시작하지 못했다");
  }
  ~MapSimulation() {
    if (camera_) camera_->stop();
    engine_->stop();
    simulator_.reset();
    engine_.reset();
    app_->shutdown();
  }

  void step() { simulator_->runner().step_once(); }  // 0.01 s
  void drive(double v, double w) {
    srf_engine::msgs::Twist twist;
    twist.linear.x = v, twist.angular.z = w;
    app_->context().topics().publish("cmd_vel_teleop", twist);
  }
  [[nodiscard]] const Pose2D& pose() const { return body_->pose; }
  [[nodiscard]] double time() const { return world_.time(); }
  [[nodiscard]] double tilt() const {  // 몸이 기운 각 (rad)
    const auto q = world_.physics()->body_pose(world_.physics()->body("base_footprint")).q;
    return std::acos(std::clamp(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]), -1.0, 1.0));
  }
  [[nodiscard]] const mjContact* touching() const {  // 로봇이 지도의 상자에 닿은 곳 (바닥 평면은 뺀다). 없으면 nullptr
    const auto* m = world_.physics()->model();
    const auto* d = world_.physics()->data();
    for (int i = 0; i < d->ncon; ++i) {
      const int a = m->geom_group[d->contact[i].geom1], b = m->geom_group[d->contact[i].geom2];
      if (std::max(a, b) == srf_simulator::kCollisionGroup && std::min(a, b) == srf_simulator::kRobotGroup) return &d->contact[i];
    }
    return nullptr;
  }
  [[nodiscard]] const MapWorld& world() const { return world_; }
  [[nodiscard]] realsense_srf::simulator::SimulatedRealSenseHardware* camera() { return camera_.get(); }

 private:
  std::shared_ptr<srf_engine::SimulatedTimeSource> time_;
  MapWorld world_;
  std::unique_ptr<srf_engine::App> app_;
  sim::HandGuidedTurtleBot* body_ = nullptr;
  std::unique_ptr<opencr_srf::simulator::SimulatedOpenCrHardware> opencr_;
  std::unique_ptr<lds03_srf::simulator::SimulatedLdsHardware> lidar_;
  std::unique_ptr<realsense_srf::simulator::SimulatedRealSenseHardware> camera_;
  std::unique_ptr<Engine> engine_;
  std::unique_ptr<srf_simulator::Simulator> simulator_;
};

struct Drive {
  bool finished = false;
  double seconds = 0.0, length = 0.0, tilt = 0.0, touched = 0.0;  // touched = 상자에 닿아 있던 시간
  Pose2D at;
};

// 길을 따라간다 (시뮬 진실 자리를 보고). 10 초 동안 5 cm 도 못 가면 낀 것
Drive follow(MapSimulation& sim, const Path& path, std::FILE* trace) {
  Drive out;
  Pose2D last = sim.pose(), mark = last;
  double mark_time = sim.time();
  const double began = mark_time;
  for (std::size_t next = 0; next < path.size();) {
    const auto& p = sim.pose();
    const double dx = path[next][0] - p.x, dy = path[next][1] - p.y;
    if (std::hypot(dx, dy) < (next + 1 == path.size() ? 0.03 : 0.08)) {
      ++next;
      continue;
    }
    const double off = std::remainder(std::atan2(dy, dx) - p.theta, 2.0 * std::numbers::pi);
    sim.drive(std::abs(off) > 0.5 ? 0.0 : 0.12 * std::cos(off), std::clamp(2.0 * off, -1.0, 1.0));
    sim.step();
    out.length += std::hypot(p.x - last.x, p.y - last.y);
    out.tilt = std::max(out.tilt, sim.tilt());
    const auto* touch = sim.touching();
    if (touch != nullptr) out.touched += 0.01;
    if (trace != nullptr) std::fprintf(trace, "%.2f %.4f %.4f %.4f %.3f %.3f %.3f\n", sim.time(), p.x, p.y, p.theta, touch ? touch->pos[0] : NAN, touch ? touch->pos[1] : NAN, touch ? touch->pos[2] : NAN);
    last = p;
    if (std::hypot(p.x - mark.x, p.y - mark.y) > 0.05 || std::abs(std::remainder(p.theta - mark.theta, 2.0 * std::numbers::pi)) > 0.3) mark = p, mark_time = sim.time();
    out.at = p;
    out.seconds = sim.time() - began;
    if (sim.time() - mark_time > 10.0 || out.tilt > 20.0 * kDeg) return out;
  }
  out.finished = true;
  return out;
}

void save(const render::Frame& frame, const std::string& path) {
  if (!QImage(frame.rgb.data(), frame.width, frame.height, frame.width * 3, QImage::Format_RGB888).save(QString::fromStdString(path))) throw std::runtime_error("그림을 못 썼다: " + path);
  std::printf("[map_world] %s\n", path.c_str());
}

void shoot(const MapSimulation& sim, const render::Vec3& eye, const render::Vec3& target, double fov, double near, const std::string& path) {
  std::vector<render::Instance> scene;
  sim.world().add_render_instances(scene, true);
  render::Camera camera;
  camera.width = 1600, camera.height = 1000, camera.near = near;
  camera.set_fov(fov);
  camera.world_from_optical = render::Pose::scale_free_look(eye, target);
  render::Frame frame;
  const auto backend = render::render_camera(camera, scene, {}, frame);
  std::printf("[map_world] 그리기: %s\n", backend.c_str());
  save(frame, path);
}

Path read_path(const std::string& file) {  // 한 줄에 x y (지도 자리, m)
  std::ifstream in(file);
  Path out;
  for (double x, y; in >> x >> y;) out.push_back({x, y});
  if (out.size() < 2 || !in.eof()) throw std::runtime_error("길을 읽지 못했다: " + file);
  return out;
}

int run(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  const std::string map = args.get("--map", ""), path_file = args.get("--path", ""), shots = args.get("--shots", ""), traces = args.get("--trace", "");
  const auto start_at = args.numbers("--start");
  const int runs = args.get("--runs", 1);
  if (args.help() || map.empty() || (start_at && start_at->size() != 3) || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: physical_ai_map_world --map DIR [--start X,Y,DEG] [--path FILE] [--runs 5] [--shots DIR] [--trace FILE]\n"
                         "  --map 은 3D 지도의 면 (surface.ply) 이 든 폴더, --path 는 한 줄에 x y (m). 판마다 출발 자리를 1 cm · 3° 안에서 흔든다\n"
                         "  --trace 는 판마다 FILE.1, FILE.2 … 에 시각 x y 방향, 상자에 닿은 자리 x y z (안 닿으면 nan)\n");
    return args.help() ? 0 : 2;
  }
  Pose2D start;
  if (start_at) start = {(*start_at)[0], (*start_at)[1], (*start_at)[2] * kDeg};
  Path path;
  if (!path_file.empty()) path = read_path(path_file);
  if (!path.empty() && !start_at) start = {path[0][0], path[0][1], std::atan2(path[1][1] - path[0][1], path[1][0] - path[0][0])};

  if (!shots.empty()) {
    std::filesystem::create_directories(shots);
    MapSimulation sim(map + "/surface.ply", start, 1, true);
    std::printf("[map_world] 상자 %zu 개\n", sim.world().boxes().size());
    for (int i = 0; i < 100; ++i) sim.step();
    const auto& p = sim.pose();
    double x = p.x, y = p.y;
    if (!path.empty()) {
      const auto [x0, x1] = std::minmax_element(path.begin(), path.end(), [](const auto& a, const auto& b) { return a[0] < b[0]; });
      const auto [y0, y1] = std::minmax_element(path.begin(), path.end(), [](const auto& a, const auto& b) { return a[1] < b[1]; });
      x = 0.5 * ((*x0)[0] + (*x1)[0]), y = 0.5 * ((*y0)[1] + (*y1)[1]);
    }
    shoot(sim, {x, y - 1.2, 5.0}, {x, y, 0.0}, 65.0 * kDeg, 3.5, shots + "/top.png");  // near = 1.5 m 위의 것 (사람 · 책상 위) 은 자른다
    const double c = std::cos(p.theta), s = std::sin(p.theta);
    shoot(sim, {p.x + 0.16 * c, p.y + 0.16 * s, 0.20}, {p.x + 1.16 * c, p.y + 1.16 * s, 0.17}, 90.0 * kDeg, 0.03, shots + "/robot_eye.png");
    shoot(sim, {p.x - 0.7 * c, p.y - 0.7 * s, 0.75}, {p.x + 0.3 * c, p.y + 0.3 * s, 0.1}, 75.0 * kDeg, 0.03, shots + "/behind.png");
    for (int i = 0; i < 100 && !sim.camera()->snapshot_color(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));  // 렌더는 다른 스레드
    if (const auto image = sim.camera()->snapshot_color()) {
      render::Frame frame;
      frame.width = static_cast<int>(image->width), frame.height = static_cast<int>(image->height), frame.rgb = image->data;
      save(frame, shots + "/wrist.png");
    } else {
      throw std::runtime_error("손목 카메라의 영상이 오지 않았다");
    }
  }
  if (path.empty()) return 0;
  int passed = 0;
  for (int i = 1; i <= runs; ++i) {
    std::mt19937 random(static_cast<std::uint32_t>(i));
    std::uniform_real_distribution<double> nudge(-1.0, 1.0);
    const Pose2D from{start.x + 0.01 * nudge(random), start.y + 0.01 * nudge(random), start.theta + 3.0 * kDeg * nudge(random)};
    MapSimulation sim(map + "/surface.ply", from, static_cast<std::uint32_t>(i), false);
    for (int k = 0; k < 100; ++k) sim.step();
    const std::unique_ptr<std::FILE, int (*)(std::FILE*)> trace(traces.empty() ? nullptr : std::fopen((traces + "." + std::to_string(i)).c_str(), "w"), &std::fclose);
    if (!traces.empty() && !trace) throw std::runtime_error("쓰지 못한다: " + traces);
    const auto r = follow(sim, path, trace.get());
    passed += r.finished;
    std::printf("[map_world] %d: %s · %.1f m · %.0f s · 기울기 최대 %.1f° · 닿은 시간 %.1f s · 끝 (%.2f, %.2f)\n", i, r.finished ? "돌았다" : "못 돌았다", r.length, r.seconds, r.tilt / kDeg, r.touched, r.at.x, r.at.y);
    std::fflush(stdout);
  }
  std::printf("[map_world] %d 번 가운데 %d 번 돌았다\n", runs, passed);
  return passed == runs ? 0 : 1;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[map_world] %s\n", error.what());
    return 1;
  }
}
