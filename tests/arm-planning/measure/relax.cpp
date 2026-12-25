// 못 본 칸 = 막힘 을 어떻게 풀면 헛거절이 줄고, 그 때문에 얼마나 부딪히게 되나 — 같은 지도 · 같은 경로에 규칙만 바꿔 견준다. 표는 relax.py 가 모아 그린다.
//   arm_planning_relax --urdf FILE.urdf --srdf FILE.srdf --mesh-dir DIR --scene empty|box|wall|shelf [--hidden] [--from 8] [--seeds 8] [--paths 40] [--device cpu]
//
// 돌려 보기 전에 정했다 (2026-12-23). unseen.cpp 의 결과를 본 뒤라 다른 seed (8 부터) 를 쓴다:
//   기준 (그대로): 빈 장면에서 헛거절 5 % 아래 · 허락한 경로의 접촉 0.
//   경로: 주행 자세 → 앞쪽 아무 자세로 곧게 (관절 0.01 rad 마다 본다). 자기 충돌 (ArmCollision, SRDF) 하는 것과 보이는 장애물에 닿는 목표는 뺀다.
//   늘 비었다고 보는 것: 지금 몸 (속까지) 과 둘레 1 칸 (칸으로 자르는 오차).
//   A  = 몸이 지나온 칸 (둘레 1 칸까지) · B3 · B5 = 시작 자세의 몸에서 3 · 5 cm 안의 못 본 칸 ·
//   C3 · C5 = 못 본 칸의 덩어리 (26 이웃) 가 상자 끝에 안 닿고, 둘레 26 이웃이 모두 빈 칸 (A 를 켰으면 지나온 칸도 빈 칸) 이고, 가장 긴 변이 3 · 5 칸 아래.
//     FreeSpace 가 2 cm 칸이라 실제로는 2 · 4 cm 로 듣는다.
//   물체 칸의 가중치 하한 0.2 · 1 · 2 (빈 칸도 같은 하한으로 잰 것만, 나머지는 FreeSpace).
//   움직임: drive = 1.2 m 를 다가옴, look1 · look3 · look5 = 이어서 카메라 숙임 59° / 30° · 0° / 위로 30° · 60° 층을 joint1 ±90° 훑기,
//     safe = 접은 자세로 다가와서 지나갈 칸이 모두 몸 · 본 빈 칸 · 지나온 칸인 움직임만으로 둘러보기, safeB = 거기에 접은 자세 둘레 3 cm (B3) 를 허락한 것.
//       후보 105 (joint1 30° 마다 x 카메라 숙임 다섯 x 팔 모양 셋) 가운데 못 본 칸이 가장 많이 보이는 것부터. 더 볼 것이 없거나 갈 곳이 없으면 끝. 물체 칸 하한 2.
//   숨긴 물체 (--hidden): 찍기 전에 장면에 넣는다. 2 · 4 · 8 cm 정육면체를 세 곳 — 어깨 위 허공 (매달린 것) · 몸 옆 바닥 · 장애물 뒤 바닥 (선반이면 아래 판 위) — 에 하나씩, 모두 아홉.
//     둘러보는 팔이 지나는 자리에는 놓지 않고, 그렇게 버린 수를 따로 센다 (= 둘러보다 부딪힐 자리).
//   놓침 = 허락한 경로 가운데 진실로 닿는 것. 닿은 칸을 비었다고 한 규칙으로 가른다 (seen = 규칙 탓이 아니다: 본 빈 칸 · 몸 둘레 1 칸).
//   최악 = 허락한 경로 가운데, 못 본 자리 어딘가에 s cm 정육면체가 통째로 숨어 있었다면 닿을 수 있는 것 (모든 자리를 훑는다. "받친" = 바닥 · 본 물체 위에 선 것만).
//   잡음 = 정말 보이는 장애물에 닿는 자세 가운데, 진짜 장애물 3 cm 안의 물체 칸에 걸리는 것.
// 결과를 본 뒤 더한 것 (seed 8–15 의 놓침이 모두 몇 mm 스친 것이라): pad = 물체 칸을 26 이웃 1 칸 부풀린다. 이 줄의 놓침은 안 본 seed (16 부터) 로도 본다.
// 자세는 진실이다 (SLAM 오차 없음). pad 밖의 규칙은 여유를 두지 않는다.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <set>
#include <sstream>

#include "arm_view.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_point_cloud_reconstruction/esdf.hpp"
#include "srf_point_cloud_reconstruction/tsdf_map.hpp"
#include "srf_simulator/robots/arm_collision.hpp"

namespace {
using namespace arm_planning;
namespace recon = srf_point_cloud_reconstruction;
using Mask = std::vector<std::uint8_t>;
using Cells = std::vector<recon::EsdfCell>;

constexpr Joints kStow{-0.0614, -2.0747, 1.5248, 0.6427};
constexpr std::array<float, 3> kWeights{0.2F, 1.0F, 2.0F};
constexpr std::array<int, 3> kSizes{2, 4, 8};
struct Rule { const char* name; bool a; int b, c; bool pad = false; };
constexpr std::array<Rule, 13> kRules{{{"strict", false, 0, 0}, {"A", true, 0, 0}, {"B3", false, 3, 0}, {"B5", false, 5, 0}, {"C3", false, 0, 3}, {"C5", false, 0, 5}, {"A+B3", true, 3, 0}, {"A+B5", true, 5, 0}, {"A+C3", true, 0, 3}, {"A+C5", true, 0, 5}, {"A+B3+C5", true, 3, 5}, {"A+pad", true, 0, 0, true}, {"A+C3+pad", true, 0, 3, true}}};

// 팔 둘레의 칸. 바닥 칸 (z < 0) 석 줄까지 담는다: 바닥에 닿는 것도 지도로 본다
struct Grid {
  recon::EsdfBox box;
  Grid() {
    const std::array<double, 3> low{kShoulderX - kReach, -kReach, -0.03}, high{kShoulderX + kReach, kReach, kShoulderZ + kReach};
    for (std::size_t k = 0; k < 3; ++k) box.low[k] = static_cast<int>(std::floor(low[k] / kVoxel)), box.size[k] = static_cast<int>(std::ceil(high[k] / kVoxel)) - box.low[k];
  }
  [[nodiscard]] int index(int x, int y, int z) const { return x < 0 || y < 0 || z < 0 || x >= box.size[0] || y >= box.size[1] || z >= box.size[2] ? -1 : x + box.size[0] * (y + box.size[1] * z); }
  [[nodiscard]] int of(const render::Vec3& p) const { return index(static_cast<int>(std::floor(p.x / kVoxel)) - box.low[0], static_cast<int>(std::floor(p.y / kVoxel)) - box.low[1], static_cast<int>(std::floor(p.z / kVoxel)) - box.low[2]); }
  [[nodiscard]] std::array<int, 3> at(int i) const { return {i % box.size[0], i / box.size[0] % box.size[1], i / (box.size[0] * box.size[1])}; }
  [[nodiscard]] render::Vec3 center(int i) const { const auto c = at(i); return {(box.low[0] + c[0] + 0.5) * kVoxel, (box.low[1] + c[1] + 0.5) * kVoxel, (box.low[2] + c[2] + 0.5) * kVoxel}; }
  [[nodiscard]] int count() const { return static_cast<int>(box.count()); }
  template <typename F>
  void around(int i, const F& f) const {  // 26 이웃 (상자 밖이면 -1)
    const auto c = at(i);
    for (int z = -1; z <= 1; ++z)
      for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x)
          if (x != 0 || y != 0 || z != 0) f(index(c[0] + x, c[1] + y, c[2] + z));
  }
  [[nodiscard]] Mask grown(const Mask& in, double radius) const {
    Mask out = in;
    const int r = static_cast<int>(radius);
    for (int i = 0; i < count(); ++i) {
      if (!in[static_cast<std::size_t>(i)]) continue;
      const auto c = at(i);
      for (int z = -r; z <= r; ++z)
        for (int y = -r; y <= r; ++y)
          for (int x = -r; x <= r; ++x)
            if (x * x + y * y + z * z <= radius * radius)
              if (const int j = index(c[0] + x, c[1] + y, c[2] + z); j >= 0) out[static_cast<std::size_t>(j)] = 1;
    }
    return out;
  }
  // 겉면 칸으로 둘러싸인 속까지
  [[nodiscard]] Mask filled(const Mask& shell) const {
    Mask outside(shell.size(), 0);
    std::vector<int> queue;
    const auto visit = [&](int i) { if (i >= 0 && !shell[static_cast<std::size_t>(i)] && !outside[static_cast<std::size_t>(i)]) outside[static_cast<std::size_t>(i)] = 1, queue.push_back(i); };
    for (int i = 0; i < count(); ++i) {
      const auto c = at(i);
      if (c[0] == 0 || c[1] == 0 || c[2] == 0 || c[0] + 1 == box.size[0] || c[1] + 1 == box.size[1] || c[2] + 1 == box.size[2]) visit(i);
    }
    for (std::size_t k = 0; k < queue.size(); ++k) {
      const auto c = at(queue[k]);
      for (const auto& d : {std::array{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}) visit(index(c[0] + d[0], c[1] + d[1], c[2] + d[2]));
    }
    for (auto& o : outside) o = !o;
    return outside;
  }
};

double farthest(const Joints& a, const Joints& b) {
  double d = 0.0;
  for (std::size_t k = 0; k < 4; ++k) d = std::max(d, std::abs(a[k] - b[k]));
  return d;
}
Joints between(const Joints& a, const Joints& b, double t) {
  Joints q;
  for (std::size_t k = 0; k < 4; ++k) q[k] = a[k] + (b[k] - a[k]) * t;
  return q;
}

// 못 본 칸 가운데 작은 덩어리 (C): empty = 빈 칸으로 치는 것
Mask pockets(const Grid& grid, const Mask& unseen, const Mask& empty, int longest) {
  Mask out(unseen.size(), 0), done(unseen.size(), 0);
  std::vector<int> group;
  for (int from = 0; from < grid.count(); ++from) {
    if (!unseen[static_cast<std::size_t>(from)] || done[static_cast<std::size_t>(from)]) continue;
    group.assign(1, from), done[static_cast<std::size_t>(from)] = 1;
    bool enclosed = true;
    std::array<int, 3> low = grid.at(from), high = low;
    for (std::size_t k = 0; k < group.size(); ++k) {
      const auto c = grid.at(group[k]);
      for (std::size_t a = 0; a < 3; ++a) low[a] = std::min(low[a], c[a]), high[a] = std::max(high[a], c[a]);
      grid.around(group[k], [&](int j) {
        if (j < 0) { enclosed = false; return; }
        const auto s = static_cast<std::size_t>(j);
        if (unseen[s]) { if (!done[s]) done[s] = 1, group.push_back(j); }
        else if (!empty[s]) enclosed = false;
      });
    }
    for (std::size_t a = 0; a < 3; ++a) enclosed = enclosed && high[a] - low[a] + 1 <= longest;
    if (enclosed) for (const int i : group) out[static_cast<std::size_t>(i)] = 1;
  }
  return out;
}

// s 칸 정육면체가 통째로 들어가는 자리들의 합. supported: 바닥 (z 칸 < 0) 이나 물체 칸 위에 선 기둥 (s x s, 높이 s 이상) 만
Mask hideouts(const Grid& grid, const Mask& room, const Mask& solid, int s, bool supported) {
  Mask out(room.size(), 0);
  const auto slab = [&](const Mask& m, int x, int y, int z, bool all) {
    for (int b = 0; b < s; ++b)
      for (int a = 0; a < s; ++a) {
        const int i = grid.index(x + a, y + b, z);
        if (const bool yes = i >= 0 && m[static_cast<std::size_t>(i)]; yes != all) return !all;
      }
    return all;
  };
  const int floor = -grid.box.low[2];  // z >= 0 인 첫 칸
  for (int y = 0; y + s <= grid.box.size[1]; ++y)
    for (int x = 0; x + s <= grid.box.size[0]; ++x)
      for (int z = floor; z < grid.box.size[2];) {
        int top = z;
        while (top < grid.box.size[2] && slab(room, x, y, top, true)) ++top;
        if (top - z >= s && (!supported || z == floor || slab(solid, x, y, z - 1, false)))
          for (int k = z; k < top; ++k)
            for (int b = 0; b < s; ++b)
              for (int a = 0; a < s; ++a) out[static_cast<std::size_t>(grid.index(x + a, y + b, k))] = 1;
        z = std::max(top, z + 1);
      }
  return out;
}

struct Path {
  std::vector<int> cells;    // 지나는 칸 (상자 안)
  bool hit = false;          // 진실로 닿는다
  std::vector<int> touched;  // 닿은 점들의 칸
  int outside = 0;           // 재는 상자를 벗어난 점 (판정에 안 들어간다)
  bool floor = false;        // 바닥에 닿았다
  double depth = 0.0;        // 가장 깊이 들어간 만큼 (m)
  std::size_t into = 0;      // 그 물체
};
struct Row {
  int clear = 0, refused = 0, refused_seen = 0, approved = 0, hit = 0, missed = 0;
  std::array<int, 4> by{};                           // 놓침: seen · A · B · C
  std::array<std::array<int, 3>, 2> risk{};          // [받친 · 아무 데][크기]
};
double percentile(std::vector<double> v, double p) { return v.empty() ? 0.0 : (std::sort(v.begin(), v.end()), v[static_cast<std::size_t>(p * static_cast<double>(v.size() - 1))]); }
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  const std::string urdf_file = args.get("--urdf", std::string()), srdf_file = args.get("--srdf", std::string()), mesh_dir = args.get("--mesh-dir", std::string()), kind = args.get("--scene", std::string("empty"));
  if (urdf_file.empty() || srdf_file.empty() || mesh_dir.empty()) return std::fprintf(stderr, "usage: arm_planning_relax --urdf FILE.urdf --srdf FILE.srdf --mesh-dir DIR --scene empty|box|wall|shelf [--hidden] [--from 8] [--seeds 8] [--paths 40] [--device cpu]\n"), 2;
  const bool hidden = args.flag("--hidden"), explain = args.flag("--explain");  // --explain: 놓친 경로마다 깊이 · 물체, 숨을 자리의 수 (진단)
  const int from = args.get("--from", 8), seeds = args.get("--seeds", 8), path_count = args.get("--paths", 40);
  const std::string device = args.get("--device", std::string("cpu"));
  std::stringstream urdf;
  urdf << std::ifstream(urdf_file).rdbuf();
  const render::RobotMesh robot(urdf.str(), mesh_dir);
  const Body body(robot);
  const srf_simulator::robots::ArmCollision self(urdf_file, srdf_file);
  const auto model = realsense_srf::sim::DepthModel::d435();
  const Grid grid;
  const std::size_t n = static_cast<std::size_t>(grid.count());
  const auto mark = [&](Mask& mask, const Joints& a, const Joints& b, double x) {  // a → b 로 가며 몸이 지나는 칸
    const int steps = 1 + static_cast<int>(farthest(a, b) / 0.02);
    for (int s = 0; s <= steps; ++s)
      body.each({x, 0.0, 0.0}, between(a, b, static_cast<double>(s) / steps), false, [&](const render::Vec3& p) {
        if (const int i = grid.of(p); i >= 0) mask[static_cast<std::size_t>(i)] = 1;
        return true;
      });
  };
  // 자기 충돌: 시작 자세에 이미 있는 접촉은 뺀다
  const auto contacts = [&](const Joints& q) {
    std::set<std::string> out;
    for (const auto& c : self.contacts(names(q))) out.insert(c.a + "/" + c.b);
    return out;
  };
  const auto folds = [&](const Joints& a, const Joints& b) {
    const auto before = contacts(a);
    const int steps = 1 + static_cast<int>(farthest(a, b) / 0.08);
    for (int s = 1; s <= steps; ++s)
      for (const auto& c : contacts(between(a, b, static_cast<double>(s) / steps)))
        if (before.count(c) == 0) return true;
    return false;
  };
  Mask shell(n, 0);
  mark(shell, kCruise, kCruise, 0.0);
  const Mask cruise = grid.filled(shell), own = grid.grown(cruise, 1.8);  // 둘레 1 칸 (26 이웃)
  std::fill(shell.begin(), shell.end(), 0), mark(shell, kStow, kStow, 0.0);
  const Mask stow = grid.filled(shell), stow_own = grid.grown(stow, 1.8);
  const std::map<int, Mask> near{{3, grid.grown(cruise, 3.0)}, {5, grid.grown(cruise, 5.0)}};
  const auto view_pose = [](const Joints& shape, double yaw, double down) { return Joints{yaw, shape[1], shape[2], down - 0.523598776 - shape[1] - shape[2]}; };  // down: 카메라 숙임 (rad)
  const std::vector<std::vector<double>> tiers{{59.0}, {30.0, 0.0}, {-30.0, -60.0}};
  const auto sweep = [&](std::size_t tier) {
    std::vector<Joints> out;
    for (const double down : tiers[tier])
      for (int deg = -90; deg <= 90; deg += 15) out.push_back(view_pose(kCruise, deg * M_PI / 180.0, down * M_PI / 180.0));
    return out;
  };
  Mask look_path(n, 0);  // 둘러보기 (look5 까지) 가 지나는 칸
  {
    Joints last = kCruise;
    for (std::size_t t = 0; t < 3; ++t) for (const auto& q : sweep(t)) mark(look_path, last, q, 0.0), last = q;
    int folded = 0;
    last = kCruise;
    for (std::size_t t = 0; t < 3; ++t) for (const auto& q : sweep(t)) folded += folds(last, q), last = q;
    std::printf("#둘러보기의 자기 충돌 %d / 65\n", folded);
  }

  std::map<std::string, std::array<std::array<Row, kRules.size()>, 3>> rows;
  std::map<std::string, std::array<std::array<int, 2>, 3>> caught;
  std::map<std::string, std::array<int, 3>> visible;  // 숨긴 물체: 수 · 물체 칸이 생긴 것 · 못 본 칸이 절반 넘는 것
  std::vector<double> read_ms, cpu_ms, gpu_ms, copy_ms;
  recon::DistanceTransform gpu("auto");
  int tried = 0, in_look = 0;
  for (int seed = from; seed < from + seeds; ++seed) {
    Scene scene = make_scene(kind, static_cast<unsigned>(seed));
    add_box(scene, {{0, 0, 2.45}, {2.5, 2.5, 0.05}}, {0.9F, 0.9F, 0.9F});  // 천장
    const std::size_t shown = scene.obstacles.size();
    std::mt19937 pick(static_cast<unsigned>(seed) + 900U);
    const auto random = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(pick); };
    if (hidden)
      for (const int size : kSizes)
        for (int region = 0; region < 3; ++region)
          for (int attempt = 0; attempt < 200; ++attempt) {
            const double h = size * 0.005;
            Box b{{0, 0, 0}, {h, h, h}};
            if (region == 0) b.center = {random(-0.25, 0.15), random(-0.2, 0.2), random(0.38, 0.58)};
            else if (region == 1) b.center = {random(-0.35, 0.05), random(0.2, 0.38) * (random(0, 1) < 0.5 ? -1 : 1), h};
            else b.center = {random(0.16, 0.32), random(-0.12, 0.12), h + (kind == "shelf" ? kLink1Z - 0.03 + 0.008 : 0.0)};
            bool clash = false, swept = false;
            for (const auto& o : scene.obstacles) {
              bool apart = false;
              for (std::size_t k = 0; k < 3; ++k) apart = apart || std::abs(o.center[k] - b.center[k]) >= o.half[k] + b.half[k] - 1e-9;
              clash = clash || !apart;
            }
            for (int i = 0; i < grid.count() && !clash; ++i) {
              const auto s = static_cast<std::size_t>(i);
              if (!cruise[s] && !stow[s] && !look_path[s]) continue;
              const auto p = grid.center(i);
              if (std::abs(p.x - b.center[0]) > h + 0.005 || std::abs(p.y - b.center[1]) > h + 0.005 || std::abs(p.z - b.center[2]) > h + 0.005) continue;
              if (cruise[s] || stow[s]) clash = true;
              else swept = true;
            }
            if (clash) continue;
            ++tried, in_look += swept;
            if (swept) continue;
            scene.obstacles.push_back(b), add_box(scene, b, {0.3F, 0.5F, 0.7F});
            break;
          }

    // 경로 · 닿는 자세는 움직임과 상관없다
    const auto any_pose = [&] { return Joints{random(-1.57, 1.57), random(-1.79, 1.57), random(-0.94, 1.38), random(-1.79, 2.04)}; };
    const auto hits_shown = [&](const render::Vec3& p) {
      for (std::size_t i = 0; i < shown; ++i) if (scene.obstacles[i].contains(p)) return true;
      return false;
    };
    std::vector<Path> paths;
    while (static_cast<int>(paths.size()) < path_count) {
      const Joints goal = any_pose();
      if (const auto p = robot.link_pose("end_effector_link", {}, names(goal)).t; p.x < kShoulderX + 0.1 || p.z < 0.03) continue;
      bool bad = false;
      body.each({}, goal, true, [&](const render::Vec3& p) { return !(bad = p.z < 0.0 || hits_shown(p)); });
      if (bad || folds(kCruise, goal)) continue;
      Path path;
      Mask seen(n, 0), hit(n, 0);
      const int steps = 1 + static_cast<int>(farthest(kCruise, goal) / 0.01);
      for (int s = 0; s <= steps; ++s)
        body.each({}, between(kCruise, goal, static_cast<double>(s) / steps), true, [&](const render::Vec3& p) {
          const int i = grid.of(p);
          if (i >= 0 && !seen[static_cast<std::size_t>(i)]) seen[static_cast<std::size_t>(i)] = 1, path.cells.push_back(i);
          path.outside += i < 0;
          if (scene.hits(p)) {
            path.hit = true, path.floor = path.floor || p.z < 0.0;
            for (std::size_t o = 0; o < scene.obstacles.size(); ++o) {
              const auto& b = scene.obstacles[o];
              if (const double d = std::min({b.half[0] - std::abs(p.x - b.center[0]), b.half[1] - std::abs(p.y - b.center[1]), b.half[2] - std::abs(p.z - b.center[2])}); d > path.depth) path.depth = d, path.into = o;
            }
            if (i >= 0 && !hit[static_cast<std::size_t>(i)]) hit[static_cast<std::size_t>(i)] = 1, path.touched.push_back(i);
          }
          return true;
        });
      paths.push_back(std::move(path));
    }
    if (explain) std::printf("#상자를 벗어나는 경로 %s seed %d: %d / %zu\n", kind.c_str(), seed, static_cast<int>(std::count_if(paths.begin(), paths.end(), [](const Path& p) { return p.outside > 0; })), paths.size());
    std::vector<std::vector<int>> colliding;  // 보이는 장애물에 닿는 자세: 장애물 3 cm 안의 칸들
    while (shown > 0 && colliding.size() < 24) {
      std::vector<int> close;
      bool hit = false;
      body.each({}, any_pose(), true, [&](const render::Vec3& p) {
        hit = hit || hits_shown(p);
        for (std::size_t k = 0; k < shown; ++k) {
          const auto& b = scene.obstacles[k];
          if (std::abs(p.x - b.center[0]) <= b.half[0] + 0.03 && std::abs(p.y - b.center[1]) <= b.half[1] + 0.03 && std::abs(p.z - b.center[2]) <= b.half[2] + 0.03)
            if (const int i = grid.of(p); i >= 0 && !own[static_cast<std::size_t>(i)]) close.push_back(i);
        }
        return true;
      });
      if (hit) colliding.push_back(std::move(close));
    }

    struct Eye {  // 지도 하나와 그것을 만든 움직임
      recon::TsdfMap map;
      Mask passed;
      Joints last;
      std::mt19937 noise;
      realsense_srf::sim::HeldNoise held;
      double stamp = 0.0;
      bool touched = false;  // 움직이다 진실로 닿았다
    };
    recon::TsdfOptions tsdf;
    tsdf.voxel_size = kVoxel, tsdf.clear_range = 8.0, tsdf.device = device;
    const auto shoot = [&](Eye& eye, double x, const Joints& q) {
      mark(eye.passed, eye.last, q, x), eye.last = q;
      const auto shot = look(robot, model, scene, {x, 0.0, 0.0}, q, eye.noise, eye.held);
      eye.map.integrate(shot.points, {}, shot.map_from_camera, eye.stamp += 0.2);
    };
    const auto evaluate = [&](const Eye& eye, const std::string& motion) {
      const Mask passed = grid.grown(eye.passed, 1.8);
      for (std::size_t w = 0; w < kWeights.size(); ++w) {
        const auto t0 = std::chrono::steady_clock::now();
        const Cells cells = recon::label_cells(eye.map, grid.box, kWeights[w]);
        const auto t1 = std::chrono::steady_clock::now();
        const auto near_cpu = recon::distance_to(cells, recon::EsdfCell::kOccupied, grid.box.size, kVoxel);
        const auto t2 = std::chrono::steady_clock::now();
        const auto near_gpu = gpu.distance_to(cells, recon::EsdfCell::kOccupied, grid.box.size, kVoxel);
        const auto t3 = std::chrono::steady_clock::now();
        if (near_cpu != near_gpu) std::printf("#GPU 거리가 CPU 와 다르다\n");
        const auto ms = [](auto a, auto b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
        read_ms.push_back(ms(t0, t1)), cpu_ms.push_back(ms(t1, t2)), gpu_ms.push_back(ms(t2, t3));
        Mask unseen(n), empty(n), solid(n), empty_a(n);
        for (std::size_t i = 0; i < n; ++i) {
          unseen[i] = !own[i] && cells[i] == recon::EsdfCell::kUnobserved, solid[i] = !own[i] && cells[i] == recon::EsdfCell::kOccupied, empty[i] = own[i] || cells[i] == recon::EsdfCell::kFree;
          empty_a[i] = empty[i] || (unseen[i] && passed[i]);
        }
        for (const auto& close : colliding)
          ++caught[motion][w][0], caught[motion][w][1] += std::any_of(close.begin(), close.end(), [&](int i) { return solid[static_cast<std::size_t>(i)]; });
        if (w == 2)
          for (std::size_t k = shown; k < scene.obstacles.size(); ++k) {
            int total = 0, dark = 0, found = 0;
            for (int i = 0; i < grid.count(); ++i)
              if (scene.obstacles[k].contains(grid.center(i))) ++total, dark += unseen[static_cast<std::size_t>(i)], found += solid[static_cast<std::size_t>(i)];
            ++visible[motion][0], visible[motion][1] += found > 0, visible[motion][2] += total > 0 && 2 * dark > total;
          }
        // 숨을 수 있는 자리: 못 본 칸에서 몸이 정말 있던 칸을 뺀 것
        Mask room(n);
        for (std::size_t i = 0; i < n; ++i) room[i] = cells[i] == recon::EsdfCell::kUnobserved && !cruise[i] && !eye.passed[i];
        std::array<std::array<Mask, 3>, 2> hide;
        if (!hidden)
          for (std::size_t s = 0; s < 3; ++s) hide[0][s] = hideouts(grid, room, solid, kSizes[s], true), hide[1][s] = hideouts(grid, room, solid, kSizes[s], false);
        if (explain && !hidden && w == 2)  // 최악을 재는 법이 비어 있지 않은가: 자리의 수와 거기 닿는 모든 안 닿는 경로 (허락과 상관없이)
          for (std::size_t s = 0; s < 3; ++s)
            for (std::size_t any = 0; any < 2; ++any) {
              const auto& m = hide[any][s];
              std::printf("#숨을 자리 %s %s %d cm %s: %d 칸, 닿는 경로 %d / %zu\n", kind.c_str(), motion.c_str(), kSizes[s], any ? "아무 데" : "받친", static_cast<int>(std::count(m.begin(), m.end(), 1)), static_cast<int>(std::count_if(paths.begin(), paths.end(), [&](const Path& p) { return std::any_of(p.cells.begin(), p.cells.end(), [&](int c) { return m[static_cast<std::size_t>(c)]; }); })), paths.size());
            }
        const Mask padded = grid.grown(solid, 1.8);
        std::map<std::pair<bool, int>, Mask> pocket;
        for (const auto& r : kRules)
          if (r.c > 0 && pocket.count({r.a, r.c}) == 0) {
            Mask left = unseen;
            if (r.a) for (std::size_t i = 0; i < n; ++i) left[i] = left[i] && !passed[i];
            pocket[{r.a, r.c}] = pockets(grid, left, r.a ? empty_a : empty, r.c);
          }
        for (std::size_t r = 0; r < kRules.size(); ++r) {
          const auto& rule = kRules[r];
          const Mask* small = rule.c > 0 ? &pocket[{rule.a, rule.c}] : nullptr;
          const Mask* close = rule.b > 0 ? &near.at(rule.b) : nullptr;
          const auto freed = [&](std::size_t i) { return rule.a && passed[i] ? 1 : close != nullptr && (*close)[i] ? 2 : small != nullptr && (*small)[i] ? 3 : 0; };
          auto& row = rows[motion][w][r];
          for (const auto& path : paths) {
            bool seen = false, dark = false;
            for (const int c : path.cells) {
              const auto i = static_cast<std::size_t>(c);
              seen = seen || (solid[i] || (rule.pad && padded[i] && !own[i])), dark = dark || (unseen[i] && freed(i) == 0);
              if (seen && dark) break;
            }
            const bool ok = !seen && !dark;
            row.approved += ok;
            if (!path.hit) {
              ++row.clear, row.refused += !ok, row.refused_seen += seen;
              if (ok && !hidden)
                for (std::size_t s = 0; s < 3; ++s)
                  for (std::size_t any = 0; any < 2; ++any) row.risk[any][s] += std::any_of(path.cells.begin(), path.cells.end(), [&](int c) { return hide[any][s][static_cast<std::size_t>(c)]; });
            } else {
              ++row.hit;
              if (!ok) continue;
              ++row.missed;
              int by = 0;
              for (const int c : path.touched) if (const auto i = static_cast<std::size_t>(c); unseen[i]) by = std::max(by, freed(i));
              ++row.by[static_cast<std::size_t>(by)];
              if (explain && rule.a && rule.b == 0 && rule.c == 0 && w == 2) {
                std::array<int, 4> label{};  // 닿은 칸: 빈 칸 · 못 본 칸 · 몸 둘레
                for (const int c : path.touched) ++label[own[static_cast<std::size_t>(c)] ? 2 : unseen[static_cast<std::size_t>(c)] ? 1 : 0];
                const auto& b = scene.obstacles[path.into];
                std::printf("#놓침 %s seed %d %s %.1f %s: %s %.0f mm 물체 (%.2f %.2f %.2f), 깊이 %.1f mm, 닿은 칸 빈 %d 못본 %d 몸둘레 %d, 바닥 %d, 상자 밖 점 %d\n", kind.c_str(), seed, motion.c_str(), static_cast<double>(kWeights[w]), rule.name, path.into < shown ? "보이는" : "숨긴", 2000.0 * b.half[0], b.center[0], b.center[1], b.center[2], 1000.0 * path.depth, label[0], label[1], label[2], path.floor, path.outside);
              }
            }
          }
        }
      }
    };

    const auto approach = [&](const Joints& q, unsigned salt) {
      auto eye = std::unique_ptr<Eye>(new Eye{recon::TsdfMap(tsdf), Mask(n, 0), q, std::mt19937(static_cast<unsigned>(seed) * 7U + salt), {}});
      eye->map.carve_free_space(true);
      for (double x = -1.2; x < 1e-6; x += 0.05) shoot(*eye, x, q);
      return eye;
    };
    {
      const auto eye = approach(kCruise, 1U);
      evaluate(*eye, "drive");
      for (std::size_t t = 0; t < 3; ++t) {
        for (const auto& q : sweep(t)) shoot(*eye, 0.0, q), shoot(*eye, 0.0, q);
        evaluate(*eye, t == 0 ? "look1" : t == 1 ? "look3" : "look5");
      }
      for (int k = 0; k < 5; ++k) {  // 예전처럼 지도 전체를 복사할 때 (견줄 값)
        const auto t0 = std::chrono::steady_clock::now();
        const auto cells = recon::label_cells(eye->map.voxels(), *eye->map.free_space(), grid.box);
        copy_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
      }
    }
    if (hidden || explain) continue;  // 진단에서는 차례 찾기를 건너뛴다
    // 본 칸만 지나며 둘러보기
    for (const bool vicinity : {false, true}) {
      const auto eye = approach(kStow, 2U);
      std::vector<Joints> views, visited{kStow};
      for (const double t : {0.0, 0.5, 1.0})
        for (const double down : {59.0, 30.0, 0.0, -30.0, -60.0})
          for (int deg = -90; deg <= 90; deg += 30) {
            const Joints q = view_pose(between(kStow, kCruise, t), deg * M_PI / 180.0, down * M_PI / 180.0);
            if (q[3] >= -1.79 && q[3] <= 2.04) views.push_back(q);
          }
      const Mask start = vicinity ? grid.grown(stow, 3.0) : stow_own;
      Cells cells;
      Mask passed;
      const auto observe = [&] { cells = recon::label_cells(eye->map, grid.box, 2.0F), passed = grid.grown(eye->passed, 1.8); };
      const auto open = [&](const Joints& a, const Joints& b) {  // 지나갈 칸이 모두 비었나
        const int steps = 1 + static_cast<int>(farthest(a, b) / 0.02);
        bool ok = true;
        for (int s = 1; s <= steps && ok; ++s)
          body.each({}, between(a, b, static_cast<double>(s) / steps), true, [&](const render::Vec3& p) {
            const int c = grid.of(p);
            if (c < 0) return ok = p.z >= 0.0;
            const auto i = static_cast<std::size_t>(c);
            return ok = start[i] || passed[i] || cells[i] == recon::EsdfCell::kFree;
          });
        return ok && !folds(a, b);
      };
      const auto go = [&](const Joints& q) {
        for (int s = 0; s <= 100 && !eye->touched; ++s) body.each({}, between(eye->last, q, s / 100.0), true, [&](const render::Vec3& p) { return !(eye->touched = scene.hits(p)); });
        shoot(*eye, 0.0, q), shoot(*eye, 0.0, q), visited.push_back(q);
      };
      observe();
      int first_unseen = 0, unseen_left = 0;
      const auto dark = [&](std::size_t i) { return cells[i] == recon::EsdfCell::kUnobserved && !start[i] && !passed[i]; };
      for (std::size_t i = 0; i < n; ++i) first_unseen += dark(i);
      while (visited.size() < 41) {
        std::vector<std::pair<int, std::size_t>> gain;
        for (std::size_t v = 0; v < views.size(); ++v) {
          const auto camera = realsense_srf::sim::depth_camera(model, robot.link_pose("camera_depth_optical_frame", {}, names(views[v])));
          const auto inverse = camera.world_from_optical.inverse();
          int count = 0;
          for (std::size_t i = 0; i < n; i += 5) {
            if (!dark(i)) continue;
            const auto p = inverse.apply(grid.center(static_cast<int>(i)));
            count += p.z > 0.08 && p.z < 0.7 && std::abs(p.x / p.z) < 0.99 && std::abs(p.y / p.z) < 0.55;
          }
          if (count >= 60) gain.emplace_back(count, v);  // 300 칸 (0.3 리터) 넘게
        }
        std::sort(gain.rbegin(), gain.rend());
        bool moved = false;
        for (const auto& [count, v] : gain) {
          const Joints q = views[v];
          const Joints* via = nullptr;
          if (open(eye->last, q)) via = &eye->last;
          else {  // 가장 가까운 지난 자세에서 (지난 자세끼리는 온 길로 돌아간다)
            const auto nearest = std::min_element(visited.begin(), visited.end(), [&](const Joints& a, const Joints& b) { return farthest(a, q) < farthest(b, q); });
            if (farthest(*nearest, eye->last) > 1e-6 && open(*nearest, q)) via = &*nearest;
          }
          if (via == nullptr) continue;
          if (via != &eye->last) eye->last = *via;
          go(q), views.erase(views.begin() + static_cast<std::ptrdiff_t>(v)), observe(), moved = true;
          break;
        }
        if (!moved) break;
      }
      bool home = false;
      for (const auto& q : visited)
        if (!home && open(q, kCruise)) home = true, eye->last = q, go(kCruise);
      observe();
      for (std::size_t i = 0; i < n; ++i) unseen_left += dark(i);
      std::printf("#%s seed %d %s: 자세 %zu, 주행 자세로 %s, 못 본 칸 %.1f → %.1f %%, 닿음 %s\n", kind.c_str(), seed, vicinity ? "safeB" : "safe", visited.size() - 1, home ? "감" : "못 감", 100.0 * first_unseen / static_cast<double>(n), 100.0 * unseen_left / static_cast<double>(n), eye->touched ? "예" : "아니오");
      if (home) evaluate(*eye, vicinity ? "safeB" : "safe");
    }
    std::fflush(stdout);
  }
  if (hidden) std::printf("#숨길 자리 후보 %d, 그중 둘러보는 팔이 치는 자리 %d\n", tried, in_look);
  for (const auto& [motion, v] : visible) if (v[0] > 0) std::printf("#숨긴 물체 %s: %d 개, 물체 칸이 생긴 것 %d, 절반 넘게 못 본 것 %d\n", motion.c_str(), v[0], v[1], v[2]);
  std::printf("#시간 p95 ms (%s 지도, 거리 %s): 상자만 읽기 %.1f · 전체 복사 %.1f · 거리 cpu %.1f · 거리 gpu %.1f\n", device.c_str(), gpu.backend_name().c_str(), percentile(read_ms, 0.95), percentile(copy_ms, 0.95), percentile(cpu_ms, 0.95), percentile(gpu_ms, 0.95));
  for (const auto& [motion, by_weight] : rows)
    for (std::size_t w = 0; w < 3; ++w) {
      const auto& c = caught[motion][w];
      for (std::size_t r = 0; r < kRules.size(); ++r) {
        const auto& x = by_weight[w][r];
        std::printf("%s\t%d\t%s\t%.1f\t%s\t%d\t%d\t%d\t%d\t%d\t%d", kind.c_str(), hidden, motion.c_str(), static_cast<double>(kWeights[w]), kRules[r].name, x.clear, x.refused, x.refused_seen, x.approved, x.hit, x.missed);
        for (const int b : x.by) std::printf("\t%d", b);
        for (const auto& s : x.risk) for (const int v : s) std::printf("\t%d", v);
        std::printf("\t%d\t%d\n", c[0], c[1]);
      }
    }
}
