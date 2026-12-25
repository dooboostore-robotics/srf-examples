// 못 본 곳을 막힌 곳으로 보면 팔이 움직일 수 있나 — 손목 D435 (시뮬 깊이 모델: 잡음 · 구멍 · 가짜 덩어리 · 최소 거리) 가 본 3D 지도에서 팔 둘레의 못 본 비율을 잰다.
//   arm_planning_unseen --urdf FILE.urdf --mesh-dir DIR [--scene box|wall|shelf] [--seeds 8] [--clear-range 8] [--min-weight 0.2] [--ceiling] [--slice DIR]
//
// 잴 것 — 돌려 보기 전에 정했다 (2026-12-23), 결과를 보고 바꾸지 않는다:
//   주 지표: 팔이 닿는 앞쪽 상자 (joint1 축에서 앞 0.42 · 좌우 0.42 · 바닥 ~ 어깨 위 0.42 m) 의 정말 빈 칸 가운데 못 본 칸의 비율. 로봇의 지금 몸은 뺀다.
//   같이 적는다: 상자 전체 (뒤쪽까지) 의 정말 빈 칸 · 앞쪽 상자의 모든 칸 (물체 속까지) ·
//     곧은 관절 경로 (주행 자세 → 앞쪽 아무 데) 가운데 정말로 안 닿는데 못 본 칸 때문에 막히는 비율 · 장애물 뒤 목표 자세가 못 본 칸에 걸리는 비율 · 정말로 닿는데 지도가 된다고 하는 비율
//   움직임 넷: still = 물체 앞에 서서 주행 자세 그대로, drive = 1.2 m 를 다가오며, look1 = 다가와서 주행 자세로 joint1 ±90° 훑기, look3 = 그것을 카메라 숙임 셋 (59° · 30° · 0°) 으로
//   첫 결과 (seed 하나) 를 보고 더한 것 — 위의 지표는 그대로 둔다: 몸이 지나온 칸을 비었다고 볼 때 못 본 칸 때문에 막히는 비율 ("지나옴") ·
//     진짜 물체에서 3 cm 넘게 떨어진, 없는 물체 칸 (가짜 깊이) 에 막히는 비율 ("헛것")
//     --ceiling (2.4 m) 을 주고 카메라를 위로도 30° · 60° 드는 층 둘을 더한 look5 · 정말로 장애물에 닿는 자세 가운데 지도의 물체 칸에 걸리는 비율 ("잡음": 못 본 칸 덕에 막힌 것은 치지 않는다)
//   멈추는 문턱: 주 지표가 절반을 넘으면 나머지를 짓지 않고 알린다. 움직임에 따라 갈리면 그것도 알린다
// 자세는 진실이다 (SLAM 오차 없음), 팔은 STL 겉면의 점으로 보고 여유는 두지 않는다. 자기 충돌은 보지 않는다.
#include <chrono>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>

#include "arm_view.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_point_cloud_reconstruction/esdf.hpp"
#include "srf_point_cloud_reconstruction/tsdf_map.hpp"

namespace {
using namespace arm_planning;
namespace recon = srf_point_cloud_reconstruction;
struct Counts {
  double front = 0, whole = 0, front_all = 0;          // 못 본 비율 (seed 마다 더한다)
  int clear_paths = 0, refused_unseen = 0, refused_seen = 0, refused_new = 0, refused_phantom = 0;  // 정말로 안 닿는 경로 · 그중 못 본 칸 / 본 물체 때문에 막힌 것
  int hit_paths = 0, missed = 0;                        // 정말로 닿는 경로 · 그중 지도가 된다고 한 것
  int goals = 0, goals_unseen = 0, goals_new = 0, colliding = 0, caught = 0;                      // 장애물 뒤 목표 자세
  double lowest = 1.0, highest = 0.0;
};
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  const std::string urdf_file = args.get("--urdf", std::string()), mesh_dir = args.get("--mesh-dir", std::string()), slice = args.get("--slice", std::string());
  if (urdf_file.empty() || mesh_dir.empty()) return std::fprintf(stderr, "usage: arm_planning_unseen --urdf FILE.urdf --mesh-dir DIR [--seeds 8] [--clear-range 8] [--slice DIR]\n"), 2;
  const int seeds = args.get("--seeds", 8);
  const double clear_range = args.get("--clear-range", 8.0);
  const bool ceiling = args.flag("--ceiling");
  std::stringstream urdf;
  urdf << std::ifstream(urdf_file).rdbuf();
  const render::RobotMesh robot(urdf.str(), mesh_dir);
  const Body body(robot);
  const auto model = realsense_srf::sim::DepthModel::d435();

  // 팔이 닿는 상자의 칸
  recon::EsdfBox box;
  const std::array<double, 3> low{kShoulderX - kReach, -kReach, 0.0}, high{kShoulderX + kReach, kReach, kShoulderZ + kReach};
  for (std::size_t k = 0; k < 3; ++k) box.low[k] = static_cast<int>(std::floor(low[k] / kVoxel)), box.size[k] = static_cast<int>(std::ceil(high[k] / kVoxel)) - box.low[k];
  const auto cell_of = [&](const render::Vec3& p) -> std::ptrdiff_t {
    const int x = static_cast<int>(std::floor(p.x / kVoxel)) - box.low[0], y = static_cast<int>(std::floor(p.y / kVoxel)) - box.low[1], z = static_cast<int>(std::floor(p.z / kVoxel)) - box.low[2];
    if (x < 0 || y < 0 || z < 0 || x >= box.size[0] || y >= box.size[1] || z >= box.size[2]) return -1;
    return x + static_cast<std::ptrdiff_t>(box.size[0]) * (y + static_cast<std::ptrdiff_t>(box.size[1]) * z);
  };
  const auto center = [&](int x, int y, int z) { return render::Vec3{(box.low[0] + x + 0.5) * kVoxel, (box.low[1] + y + 0.5) * kVoxel, (box.low[2] + z + 0.5) * kVoxel}; };

  // 지금 몸 (주행 자세) 이 차지한 칸 + 둘레 2 칸 (속이 찬 부품의 안쪽까지)
  std::vector<std::uint8_t> own(box.count(), 0);
  body.each({}, kCruise, false, [&](const render::Vec3& p) {
    for (int dz = -2; dz <= 2; ++dz)
      for (int dy = -2; dy <= 2; ++dy)
        for (int dx = -2; dx <= 2; ++dx)
          if (const auto at = cell_of({p.x + dx * kVoxel, p.y + dy * kVoxel, p.z + dz * kVoxel}); at >= 0) own[static_cast<std::size_t>(at)] = 1;
    return true;
  });

  std::printf("상자 %d x %d x %d 칸 (1 cm), 몸 %.1f %%, clear_range %.1f m\n", box.size[0], box.size[1], box.size[2], 100.0 * static_cast<double>(std::count(own.begin(), own.end(), 1)) / static_cast<double>(box.count()), clear_range);
  std::printf("%-6s %-6s | 못 본 %%: 앞(주) [최소 최대]  전체  앞 모든칸 | 안 닿는 경로: 수  못봄 %%  본것 %%  지나옴 %%  헛것 %% | 닿는 경로: 수  놓침 %% | 뒤 목표: 수  못봄 %%  지나옴 %% | 닿는 자세: 수  잡음 %%\n", "장면", "움직임");
  std::vector<double> label_ms, distance_ms;
  for (const std::string kind : {"box", "wall", "shelf"}) {
    if (const auto only = args.get("--scene", kind); only != kind) continue;
    std::map<std::string, Counts> rows;
    for (int seed = 0; seed < seeds; ++seed) {
      Scene scene = make_scene(kind, static_cast<unsigned>(seed));
      if (ceiling) scene.instances.push_back({render::make_box(5.0, 5.0, 0.1), render::Pose::translation(0.0, 0.0, 2.45), render::solid({0.9F, 0.9F, 0.9F}), -1, nullptr});
      std::mt19937 noise(static_cast<unsigned>(seed) + 100U);
      realsense_srf::sim::HeldNoise held;
      recon::TsdfOptions tsdf;
      tsdf.voxel_size = kVoxel, tsdf.clear_range = clear_range, tsdf.min_weight = args.get("--min-weight", tsdf.min_weight), tsdf.device = "cpu";
      recon::TsdfMap map(tsdf);
      map.carve_free_space(true);
      double stamp = 0.0;
      std::vector<std::uint8_t> passed(box.count(), 0);  // 몸이 지나온 칸 (둘레 한 칸까지)
      Joints last = kCruise;
      const auto pass = [&](double x, const Joints& q) {
        double farthest = 0.0;
        for (std::size_t k = 0; k < 4; ++k) farthest = std::max(farthest, std::abs(q[k] - last[k]));
        const int steps = 1 + static_cast<int>(farthest / 0.03);
        for (int s = 1; s <= steps; ++s) {
          Joints at;
          for (std::size_t k = 0; k < 4; ++k) at[k] = last[k] + (q[k] - last[k]) * s / steps;
          body.each({x, 0.0, 0.0}, at, false, [&](const render::Vec3& p) {
            for (const auto& d : {std::array{0, 0, 0}, {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}})
              if (const auto c = cell_of({p.x + d[0] * kVoxel, p.y + d[1] * kVoxel, p.z + d[2] * kVoxel}); c >= 0) passed[static_cast<std::size_t>(c)] = 1;
            return true;
          });
        }
        last = q;
      };
      const auto shoot = [&](double x, const Joints& q) {
        const srf_engine::msgs::Pose2D base{x, 0.0, 0.0};
        pass(x, q);
        const auto shot = look(robot, model, scene, base, q, noise, held);
        map.integrate(shot.points, {}, shot.map_from_camera, stamp += 0.2);
      };
      const auto evaluate = [&](const std::string& motion) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto cells = recon::label_cells(map.voxels(), *map.free_space(), box);
        const auto t1 = std::chrono::steady_clock::now();
        const auto distance = recon::distance_to(cells, recon::EsdfCell::kOccupied, box.size, kVoxel);
        const auto t2 = std::chrono::steady_clock::now();
        label_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count()), distance_ms.push_back(std::chrono::duration<double, std::milli>(t2 - t1).count());
        auto& row = rows[motion];
        double front_n = 0, front_u = 0, whole_n = 0, whole_u = 0, all_n = 0, all_u = 0;
        std::size_t at = 0;
        for (int z = 0; z < box.size[2]; ++z)
          for (int y = 0; y < box.size[1]; ++y)
            for (int x = 0; x < box.size[0]; ++x, ++at) {
              if (own[at]) continue;
              const auto p = center(x, y, z);
              const bool unseen = cells[at] == recon::EsdfCell::kUnobserved, empty = !scene.hits(p), front = p.x >= kShoulderX;
              if (front) ++all_n, all_u += unseen;
              if (!empty) continue;
              ++whole_n, whole_u += unseen;
              if (front) ++front_n, front_u += unseen;
            }
        row.front += front_u / front_n, row.whole += whole_u / whole_n, row.front_all += all_u / all_n;
        row.lowest = std::min(row.lowest, front_u / front_n), row.highest = std::max(row.highest, front_u / front_n);
        if (!slice.empty() && seed == 0) std::ofstream(slice + "/" + kind + "-" + motion + ".cells", std::ios::binary).write(reinterpret_cast<const char*>(cells.data()), static_cast<std::streamsize>(cells.size()));

        // 자세 하나: 진실로 닿나 · 지도로 못 본 칸 / 물체 칸에 걸리나 (지금 몸이 있는 칸은 비었다)
        struct Touch { bool truth = false, unseen = false, seen = false, fresh = false, phantom = false, obstacle = false; std::string where; };
        std::ofstream where;  // 정말로 안 닿는 곧은 경로가 못 본 칸 · 물체 칸에 걸린 자리 (그림)
        if (!slice.empty() && seed == 0) where.open(slice + "/" + kind + "-" + motion + ".hits");
        const auto touch = [&](const Joints& q, Touch& t) {
          body.each({}, q, true, [&](const render::Vec3& p) {
            t.truth = t.truth || scene.hits(p), t.obstacle = t.obstacle || (p.z >= 0.0 && scene.hits(p));
            if (const auto c = cell_of(p); c >= 0 && !own[static_cast<std::size_t>(c)]) {
              const auto cell = cells[static_cast<std::size_t>(c)];
              t.fresh = t.fresh || (cell == recon::EsdfCell::kUnobserved && !passed[static_cast<std::size_t>(c)]), t.phantom = t.phantom || (cell == recon::EsdfCell::kOccupied && !scene.near(p, 0.03));
              t.unseen = t.unseen || cell == recon::EsdfCell::kUnobserved, t.seen = t.seen || cell == recon::EsdfCell::kOccupied;
              if (where.is_open() && cell != recon::EsdfCell::kFree) t.where += std::to_string(cell == recon::EsdfCell::kOccupied) + ' ' + std::to_string(p.x) + ' ' + std::to_string(p.y) + ' ' + std::to_string(p.z) + '\n';
            }
            return true;
          });
        };
        std::mt19937 pick(static_cast<unsigned>(seed) + 500U);  // 움직임마다 같은 목표
        const auto random = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(pick); };
        const auto any_pose = [&] { return Joints{random(-1.57, 1.57), random(-1.79, 1.57), random(-0.94, 1.38), random(-1.79, 2.04)}; };
        const auto tip = [&](const Joints& q) { return robot.link_pose("end_effector_link", {}, names(q)).t; };
        for (int i = 0; i < 12;) {  // 앞쪽 아무 데로 곧게
          const Joints goal = any_pose();
          Touch end;
          if (const auto p = tip(goal); p.x < kShoulderX + 0.1 || p.z < 0.03) continue;
          touch(goal, end);
          if (end.truth) continue;
          ++i;
          double farthest = 0.0;
          for (std::size_t k = 0; k < 4; ++k) farthest = std::max(farthest, std::abs(goal[k] - kCruise[k]));
          const int steps = static_cast<int>(std::ceil(farthest / 0.03));
          Touch path;
          for (int s = 0; s <= steps; ++s) {
            Joints q;
            for (std::size_t k = 0; k < 4; ++k) q[k] = kCruise[k] + (goal[k] - kCruise[k]) * s / steps;
            touch(q, path);
          }
          if (path.truth) ++row.hit_paths, row.missed += !path.seen && !path.unseen;
          else ++row.clear_paths, row.refused_unseen += path.unseen, row.refused_seen += path.seen, row.refused_new += path.fresh, row.refused_phantom += path.phantom, where << path.where;
        }
        for (int i = 0; i < 24;) {  // 정말로 장애물에 닿는 자세
          Touch end;
          touch(any_pose(), end);
          if (!end.obstacle) continue;
          ++i, ++row.colliding, row.caught += end.seen;
        }
        for (int i = 0, tries = 0; i < 12 && tries < 200000; ++tries) {  // 장애물 뒤 (선반 사이) 의 목표 자세
          const Joints goal = any_pose();
          const auto p = tip(goal);
          const std::array<double, 3> t{p.x, p.y, p.z};
          bool inside = true;
          for (std::size_t k = 0; k < 3; ++k) inside = inside && t[k] >= scene.goal_low[k] && t[k] <= scene.goal_high[k];
          if (!inside) continue;
          Touch end;
          touch(goal, end);
          if (end.truth) continue;
          ++i, ++row.goals, row.goals_unseen += end.unseen, row.goals_new += end.fresh;
        }
      };
      for (int i = 0; i < 5; ++i) shoot(0.0, kCruise);
      evaluate("still");
      for (double x = -1.2; x < 1e-6; x += 0.05) shoot(x, kCruise);
      evaluate("drive");
      const auto sweep = [&](double lift) {  // lift: 카메라를 그만큼 든다 (joint4)
        for (int deg = -90; deg <= 90; deg += 15) shoot(0.0, {deg * M_PI / 180.0, kCruise[1], kCruise[2], kCruise[3] - lift}), shoot(0.0, {deg * M_PI / 180.0, kCruise[1], kCruise[2], kCruise[3] - lift});
      };
      sweep(0.0);
      evaluate("look1");
      sweep(0.504), sweep(1.028);
      evaluate("look3");
      if (ceiling) sweep(1.552), sweep(2.076), evaluate("look5");
    }
    const auto percent = [](double a, double b) { return b > 0 ? 100.0 * a / b : 0.0; };
    for (const std::string motion : {"still", "drive", "look1", "look3", "look5"}) {
      if (rows.count(motion) == 0) continue;
      const auto& r = rows[motion];
      std::printf("%-6s %-6s | %5.1f [%5.1f %5.1f]  %5.1f  %5.1f | %3d  %5.1f  %5.1f  %5.1f  %5.1f | %3d  %5.1f | %3d  %5.1f  %5.1f | %3d  %5.1f\n", kind.c_str(), motion.c_str(), 100 * r.front / seeds, 100 * r.lowest, 100 * r.highest, 100 * r.whole / seeds, 100 * r.front_all / seeds,
                  r.clear_paths, percent(r.refused_unseen, r.clear_paths), percent(r.refused_seen, r.clear_paths), percent(r.refused_new, r.clear_paths), percent(r.refused_phantom, r.clear_paths), r.hit_paths, percent(r.missed, r.hit_paths), r.goals, percent(r.goals_unseen, r.goals), percent(r.goals_new, r.goals), r.colliding, percent(r.caught, r.colliding));
    }
    std::fflush(stdout);
  }
  const auto p95 = [](std::vector<double> v) { std::sort(v.begin(), v.end()); return v[static_cast<std::size_t>(0.95 * static_cast<double>(v.size() - 1))]; };
  std::printf("칸 가르기 p95 %.1f ms (칸 읽기 포함) · 거리 p95 %.1f ms (cpu 한 스레드)\n", p95(label_ms), p95(distance_ms));
}
