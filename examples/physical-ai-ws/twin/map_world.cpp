#include "map_world.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "srf_engine/cloud_io.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/render/surface_instance.hpp"

namespace physical_ai::twin {

namespace {
using Point = std::array<float, 3>;
using Triangle = std::array<std::uint32_t, 3>;
using Cell = std::pair<int, int>;

Point cross(const Point& a, const Point& b, const Point& c) {  // 길이 = 넓이의 두 배
  const float u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
  return {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
}

int index(double value, double cell) { return static_cast<int>(std::floor(value / cell)); }

// 0.2 m 칸마다 바닥 높이. 바닥이 안 보인 칸은 가장 가까운 칸의 것, 하나도 없으면 0
class Floor {
 public:
  Floor(std::span<const Point> positions, std::span<const Triangle> triangles) {
    std::map<Cell, std::vector<float>> heights;
    for (const auto& t : triangles) {
      const auto &a = positions[t[0]], &b = positions[t[1]], &c = positions[t[2]];
      const auto n = cross(a, b, c);
      const float z = (a[2] + b[2] + c[2]) / 3.0F;
      if (std::abs(z) < 0.15F && n[2] > 0.9F * std::hypot(n[0], n[1], n[2])) heights[{index((a[0] + b[0] + c[0]) / 3.0, kCell), index((a[1] + b[1] + c[1]) / 3.0, kCell)}].push_back(z);
    }
    for (auto& [cell, z] : heights) {
      if (z.size() <= 30) continue;  // 몇 조각뿐이면 바닥이 아닐 수 있다
      std::nth_element(z.begin(), z.begin() + static_cast<std::ptrdiff_t>(z.size() / 2), z.end());
      seen_[cell] = z[z.size() / 2];
    }
    known_ = seen_;
  }
  double at(double x, double y) {
    const Cell cell{index(x, kCell), index(y, kCell)};
    const auto [it, fresh] = known_.try_emplace(cell, 0.0F);
    if (fresh) {
      double best = 1e18;
      for (const auto& [other, z] : seen_)
        if (const double d = std::hypot(other.first - cell.first, other.second - cell.second); d < best) best = d, it->second = z;
    }
    return it->second;
  }

 private:
  static constexpr double kCell = 0.2;
  std::map<Cell, float> seen_, known_;
};
}  // namespace

std::vector<MapBox> collision_boxes(std::span<const Point> positions, std::span<const Triangle> triangles, double cell, double top) {
  Floor floor(positions, triangles);
  std::map<Cell, std::vector<int>> columns;  // (y, x) 칸 → 면이 지나는 높이 칸들
  const int layers = static_cast<int>(std::lround(top / cell));
  for (const auto& t : triangles) {
    const auto &a = positions[t[0]], &b = positions[t[1]], &c = positions[t[2]];
    const auto edge = [](const Point& p, const Point& q) { return std::hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]); };
    const int n = std::max(1, static_cast<int>(std::ceil(std::max({edge(a, b), edge(b, c), edge(c, a)}) / (0.5 * cell))));  // 칸보다 큰 삼각형도 빠짐없이
    for (int i = 0; i < n; ++i)
      for (int j = 0; i + j < n; ++j) {
        const float u = (static_cast<float>(i) + 1.0F / 3.0F) / static_cast<float>(n), v = (static_cast<float>(j) + 1.0F / 3.0F) / static_cast<float>(n), w = 1.0F - u - v;
        const double x = w * a[0] + u * b[0] + v * c[0], y = w * a[1] + u * b[1] + v * c[1], z = w * a[2] + u * b[2] + v * c[2] - floor.at(x, y);
        if (const int layer = index(z, cell); layer >= 1 && layer < layers) columns[{index(y, cell), index(x, cell)}].push_back(layer);
      }
  }

  // 세로로 이어진 칸 = 구간. 구간이 같은 옆 칸끼리 (x 로 길게, 다음 y 로) 한 상자로
  using Run = std::tuple<int, int, int, int>;  // 아래, 위, y, x
  std::map<Run, bool> runs;                    // 값 = 이미 상자에 들었다
  for (auto& [at, layers_seen] : columns) {
    std::sort(layers_seen.begin(), layers_seen.end());
    layers_seen.erase(std::unique(layers_seen.begin(), layers_seen.end()), layers_seen.end());
    if (layers_seen.size() == 1 && layers_seen.front() == 1) continue;  // 바닥의 출렁임
    for (std::size_t i = 0; i < layers_seen.size();) {
      std::size_t end = i + 1;
      while (end < layers_seen.size() && layers_seen[end] == layers_seen[end - 1] + 1) ++end;
      runs[{layers_seen[i], layers_seen[end - 1] + 1, at.first, at.second}] = false;
      i = end;
    }
  }
  std::vector<MapBox> out;
  for (auto& [run, used] : runs) {
    if (used) continue;
    const auto [low, high, y, x] = run;
    const auto open = [&](int yy, int xx) {
      const auto it = runs.find({low, high, yy, xx});
      return it != runs.end() && !it->second;
    };
    int width = 1, depth = 1;
    while (open(y, x + width)) ++width;
    const auto row = [&](int yy) {
      for (int k = 0; k < width; ++k)
        if (!open(yy, x + k)) return false;
      return true;
    };
    while (row(y + depth)) ++depth;
    for (int j = 0; j < depth; ++j)
      for (int k = 0; k < width; ++k) runs[{low, high, y + j, x + k}] = true;
    out.push_back({{x * cell, y * cell, low == 1 ? 0.0 : low * cell}, {(x + width) * cell, (y + depth) * cell, high * cell}});  // 바닥에 닿은 것은 바닥까지
  }
  return out;
}

MapWorld::MapWorld(const std::string& ply) {
  std::vector<Point> positions;
  std::vector<std::array<std::uint8_t, 3>> colors;
  srf_engine::PlyMesh faces;
  if (!srf_engine::read_ply(ply, positions, colors, &faces)) throw std::runtime_error("지도의 면을 읽지 못했다: " + ply);
  const std::span<const Triangle> all(faces.triangles), seen = all.first(all.size() - faces.filled), filled = all.last(faces.filled);
  if (seen.empty()) throw std::runtime_error("본 면이 없다: " + ply);

  std::vector<Point> normals(positions.size(), Point{});
  for (const auto& t : all) {
    const auto n = cross(positions[t[0]], positions[t[1]], positions[t[2]]);
    for (const auto v : t)
      for (std::size_t k = 0; k < 3; ++k) normals[v][k] += n[k];
  }
  for (auto& n : normals) {
    const float length = std::max(1e-12F, std::hypot(n[0], n[1], n[2]));
    for (auto& k : n) k /= length;
  }
  if (auto instance = srf_simulator::render::surface_instance(positions, normals, colors, seen)) seen_.push_back(std::move(*instance));
  if (auto instance = srf_simulator::render::surface_instance(positions, normals, colors, filled)) {
    instance->material.blend = srf_simulator::render::Blend::Alpha;
    instance->material.see_through = true;
    instance->material.opacity = 0.35F;
    filled_.push_back(std::move(*instance));
  }

  auto& physics = enable_physics();  // 바닥 평면 z = 0
  srf_simulator::Mesh scan;          // 라이다가 맞는 면: 라이다가 볼 수 있는 높이만 (다 넣으면 컴파일이 1.5 초)
  std::vector<std::uint32_t> renamed(positions.size(), UINT32_MAX);
  for (const auto& t : seen) {
    if (std::any_of(t.begin(), t.end(), [&](std::uint32_t v) { return positions[v][2] < 0.02F || positions[v][2] > 1.0F; })) continue;
    for (const auto v : t) {
      if (renamed[v] == UINT32_MAX) renamed[v] = static_cast<std::uint32_t>(scan.positions.size()), scan.positions.push_back(positions[v]);
      scan.indices.push_back(renamed[v]);
    }
  }
  if (!scan.indices.empty()) physics.add_mesh_geom(physics.world_body(), scan);
  boxes_ = collision_boxes(positions, seen);
  for (const auto& box : boxes_) {
    mjsGeom* g = mjs_addGeom(physics.world_body(), nullptr);
    g->type = mjGEOM_BOX;
    for (std::size_t k = 0; k < 3; ++k) g->size[k] = 0.5 * (box.high[k] - box.low[k]), g->pos[k] = 0.5 * (box.high[k] + box.low[k]);
    g->contype = srf_simulator::kEnvironmentContype, g->conaffinity = srf_simulator::kEnvironmentConaffinity;
    g->group = srf_simulator::kCollisionGroup;  // 광선은 위의 면에 맞는다
  }
  physics.changed();
}

void MapWorld::add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool truth) const {
  out.insert(out.end(), seen_.begin(), seen_.end());
  if (!truth) return;  // 카메라: 짐작한 면은 안 보인다. 로봇은 카메라 시뮬이 더한다
  for (const auto& draw : robots_) draw.mesh->add_instances(draw.robot->pose, draw.robot->state().joints, out);
  out.insert(out.end(), filled_.begin(), filled_.end());
}

}  // namespace physical_ai::twin
