// 지도로 만든 세상 (map_world) 의 채점 재료를 글 · 원본으로 낸다: 상자 · 로봇을 놓았을 때의 부딪힘 · 시뮬 D435 의 깊이
//   physical_ai_map_world_score --map DIR | --maze SEED  [--boxes OUT] [--poses FILE --out OUT] [--cameras FILE --out OUT]
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <exception>
#include <fstream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "map_world.hpp"
#include "realsense_srf/sim/depth_model.hpp"
#include "realsense_srf/sim/simulated_realsense.hpp"
#include "robot/hand_guided_turtlebot.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/worlds/maze_world.hpp"

using namespace physical_ai;

namespace {
template <std::size_t N>
std::vector<std::array<double, N>> read_rows(const std::string& file) {
  std::ifstream in(file);
  std::vector<std::array<double, N>> out;
  for (std::array<double, N> row; in >> row[0];) {
    for (std::size_t i = 1; i < N; ++i) in >> row[i];
    if (!in) throw std::runtime_error("줄이 모자라다: " + file);
    out.push_back(row);
  }
  if (out.empty() || !in.eof()) throw std::runtime_error("읽지 못했다: " + file);
  return out;
}

// 정답: 시뮬 미로의 벽 + 12 cm 짜리 기둥 하나 (4 cm 짜리 퍽은 map_world 가 일부러 안 부딪히는 높이라 뺀다)
class MazeTruth final : public srf_simulator::World {
 public:
  explicit MazeTruth(std::uint32_t seed) {
    const srf_simulator::worlds::MazeWorld maze(10, seed);
    enable_physics();
    for (auto wall : maze.walls()) wall.mesh.reset(), add_wall(wall);
    for (const auto& object : maze.objects())
      if (object->height > 0.10) add(std::make_unique<srf_simulator::Solid>(srf_simulator::SolidShape::Cylinder, object->radius, object->radius, object->height, 0.0, srf_simulator::Color{}), object->pose);
  }
};

std::unique_ptr<std::FILE, int (*)(std::FILE*)> open(const std::string& path) {
  std::unique_ptr<std::FILE, int (*)(std::FILE*)> file(std::fopen(path.c_str(), "wb"), &std::fclose);
  if (!file) throw std::runtime_error("쓰지 못한다: " + path);
  return file;
}

// 자리 (x y yaw) 마다 로봇을 놓고 바닥 아닌 것과의 가장 가까운 거리 (m). 음수 = 겹친 깊이, kReach = 그보다 멀다
void probe(srf_simulator::World& world, const std::string& file_in, const std::string& out) {
  constexpr double kReach = 0.06;
  const auto poses = read_rows<3>(file_in);
  world.add(std::make_unique<sim::HandGuidedTurtleBot>(false, 1, PHYSICAL_AI_URDF, PHYSICAL_AI_SRDF), srf_engine::msgs::Pose2D{poses[0][0], poses[0][1], 0.0});
  world.step(0.01);
  auto& physics = *world.physics();
  auto* m = const_cast<mjModel*>(physics.model());  // 여기서만 쓰고 버리는 모델: 닿기 전의 거리도 접촉으로 받는다
  auto* d = physics.data();
  const auto robot = [&](int g) { return m->geom_group[g] == srf_simulator::kRobotGroup; };
  for (int g = 0; g < m->ngeom; ++g)
    if (!robot(g) && m->geom_type[g] != mjGEOM_PLANE) m->geom_margin[g] = kReach;
  const auto file = open(out);
  for (const auto& [x, y, yaw] : poses) {
    physics.place("base_footprint", {x, y, 0.0, {std::cos(yaw / 2), 0.0, 0.0, std::sin(yaw / 2)}});
    mj_fwdPosition(m, d);
    double nearest = kReach;
    for (int i = 0; i < d->ncon; ++i) {
      const auto& c = d->contact[i];
      if (m->geom_type[c.geom1] != mjGEOM_PLANE && m->geom_type[c.geom2] != mjGEOM_PLANE && robot(c.geom1) != robot(c.geom2)) nearest = std::min(nearest, static_cast<double>(c.dist));
    }
    std::fprintf(file.get(), "%.4f\n", nearest);
  }
  for (int i = 0; i < mjNWARNING; ++i)
    if (d->warning[i].number > 0) throw std::runtime_error(std::string("MuJoCo: ") + mju_warningText(i, d->warning[i].lastinfo));
}

// 카메라 자리 (광학 프레임, x y z + 회전 행렬 9) 마다 시뮬 D435 의 깊이 (16UC1, mm) 를 이어 쓴다
//   filled = 채운 (짐작한) 면도 그린다. lens = 폭 높이 fx fy cx cy: 견줄 진짜 카메라의 공장 보정값
void shoot(const twin::MapWorld& world, const std::string& cameras, const std::vector<double>& lens, const std::string& out, bool noisy, bool filled) {
  realsense_srf::sim::SimulatedRealSenseOptions options;
  options.model.depth_width = static_cast<int>(lens[0]), options.model.depth_height = static_cast<int>(lens[1]);
  const double sx = 640.0 / lens[0], sy = 360.0 / lens[1];  // 모델의 값은 640x360 에서 쓴다
  options.model.depth = {lens[2] * sx, lens[3] * sy, lens[4] * sx, lens[5] * sy};
  std::vector<srf_simulator::render::Instance> scene;
  world.add_render_instances(scene, filled);
  for (auto& instance : scene) instance.material.see_through = false, instance.material.blend = srf_simulator::render::Blend::Opaque, instance.material.opacity = 1.0F;  // --filled: 비치는 면은 깊이에 안 잡힌다
  std::mt19937 random(1);
  const auto file = open(out);
  for (const auto& row : read_rows<12>(cameras)) {
    srf_simulator::render::Pose pose;
    pose.t = {row[0], row[1], row[2]};
    for (std::size_t i = 0; i < 9; ++i) pose.r[i / 3][i % 3] = row[3 + i];
    const auto camera = realsense_srf::sim::depth_camera(options.model, pose);
    const auto depth = realsense_srf::sim::render_depth(options.model, camera, scene, options.lighting, {}, noisy ? &random : nullptr);
    if (std::fwrite(depth.data(), 2, depth.size(), file.get()) != depth.size()) throw std::runtime_error("다 쓰지 못했다: " + out);
  }
}

int run(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--no-noise", "--filled"});
  const std::string map = args.get("--map", ""), boxes = args.get("--boxes", ""), poses = args.get("--poses", ""), cameras = args.get("--cameras", ""), out = args.get("--out", "");
  const bool maze = args.value("--maze").has_value(), noisy = !args.flag("--no-noise"), filled = args.flag("--filled");
  const int seed = args.get("--maze", 0);
  const auto lens = args.numbers("--lens").value_or(std::vector<double>{});
  if (args.help() || map.empty() != maze || (maze && poses.empty()) || (!poses.empty() && !cameras.empty()) || ((!poses.empty() || !cameras.empty()) && out.empty()) || cameras.empty() == (lens.size() == 6) || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: physical_ai_map_world_score --map DIR [--boxes OUT] [--poses FILE --out OUT | --cameras FILE --lens W,H,FX,FY,CX,CY --out OUT [--no-noise] [--filled]]\n"
                         "       physical_ai_map_world_score --maze SEED --poses FILE --out OUT      (정답: 시뮬 미로)\n");
    return args.help() ? 0 : 2;
  }
  if (maze) {
    MazeTruth truth(static_cast<std::uint32_t>(seed));
    probe(truth, poses, out);
    return 0;
  }
  twin::MapWorld world(map + "/surface.ply");
  if (!boxes.empty()) {
    const auto file = open(boxes);
    for (const auto& b : world.boxes()) std::fprintf(file.get(), "%.3f %.3f %.3f %.3f %.3f %.3f\n", b.low[0], b.low[1], b.low[2], b.high[0], b.high[1], b.high[2]);
  }
  if (!poses.empty()) probe(world, poses, out);
  if (!cameras.empty()) shoot(world, cameras, lens, out, noisy, filled);
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[map_world_score] %s\n", error.what());
    return 1;
  }
}
