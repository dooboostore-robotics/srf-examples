#include "world/recycling_world.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <sstream>

#include "srf_simulator/objects/cardboard_box/cardboard_box.hpp"
#include "srf_simulator/objects/recycling_bin/recycling_bin.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/render/textures.hpp"

namespace rl_recycling::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;
constexpr double kDropHeight = 0.03;  // 수거함 밖에서 이보다 높이서 떨어지면 낙하

using srf_simulator::render::Pose;

Pose up(double z) { return Pose::translation(0, 0, z); }

// 수거함 이름 (시설의 BinSpec::name) 이 곧 분류 이름 (can · pet · paper)
Category bin_category(const srf_simulator::worlds::BinSpec& bin) { return parse_category(bin.name).value_or(Category::Other); }

std::string fixed(double value, int digits) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.*f", digits, value);
  return text;
}

// ---- 찌그러짐 (MuJoCo 연성 껍질) ----
// 물품 몸 (free) 에 속심 (원래 모양 볼록 껍질 — 바닥 · 상자 · 다른 물품과 닿는다) 과 노드 8 개 (상자 모서리, 3 축 slide 스프링) 가 있고,
//   노드가 trilinear 로 움직이는 속 찬 껍질 (flex dim 3) 이 로봇 (손가락 · 몸통) 과 닿는다 → 쥐거나 박으면 눌린다.
//   얼마나 눌리나는 노드 관절 범위 (core: 최대로 눌린 굵기 비) 까지. 노드는 x · y 로만 움직인다 (물품당 16 자유도 —
//   시제품에서 물품 20 개면 강체만일 때보다 물리 한 스텝이 2~3 배. 이 노트북에서 시뮬레이터 10 배속은 그대로 나온다).
//   충돌 비트: 바깥 속심 ct 8 · ca 9 (환경 · 물품), 안 속심 ct 16 · ca 2 (로봇), 껍질 ct 4 · ca 2 (로봇)
//   (환경 ct 1 · ca 3, 로봇 ct 2 · ca 1 은 그대로)
//   시제품 (MuJoCo 3.3.0, 손가락 10 N): PET K 300 → 17 mm 눌리고 들어도 안 빠진다. 노드 관성 K·1e-5 아래면 2 ms 스텝에서 튄다.
//   RL_RECYCLING_SOFT_ITEMS=0 이면 예전처럼 단단한 몸만.
struct SoftSpec {
  double k = 0.0;      // 노드 스프링 (N/m, 축마다)
  double core = 1.0;   // 속심 굵기 비 (= 최대로 눌린 굵기)
  double yield = 0.0;  // 이보다 더 눌리면 남는다 (m)
};

// 강성은 손가락 10 N 기준 어림 (자료 못 찾음): 빈 220 ml PET 는 손으로 쉽게 눌리고 (≈ 2 cm), 빈 캔은 쥐어서는 거의 안 들어가며
//   (≈ 1 mm) 세게 박거나 짓눌러야 남는다, 종이팩은 그 사이. 찬 병 · 캔은 닫힌 액체가 버텨 훨씬 단단하다.
//   (첫 시드 시험: 캔 K 3000 · 항복 0.8 mm 이면 쥘 때마다 6 mm 씩 남아 너무 물렀다)
SoftSpec soft_spec(const RecyclableItem& item) {
  static const bool enabled = [] {
    const char* e = std::getenv("RL_RECYCLING_SOFT_ITEMS");
    return e == nullptr || std::string(e) != "0";
  }();
  if (!enabled) return {};
  switch (item.category) {
    // 덜 찌그러지게 (사용자 2026-12-13): 쥐어도 그리퍼에 잡힐 만큼만 — 빈 PET 300 N/m · 속심 60 % 는 10 N 에 3 cm 넘게 눌려 손가락 사이로 빠졌다.
    //   집기 벤치 (진실값 위치, 120 회): 예전 값 51 · 이 값 61 · 연성 끔 66, 흔들면 빠짐 29 → 14 (단단할 때 13)
    case Category::Pet: return {1500.0 + 3000.0 * item.fill, 0.85, 0.008};
    case Category::Can: return {6000.0 + 5000.0 * item.fill, 0.92, 0.0015};
    case Category::Paper: return {2000.0, 0.85, 0.002};
    default: return {};
  }
}

// 몸 기준 (원점 = 물품 가운데) 부품 꼭짓점
template <class F>
void for_body_vertices(const RecyclableItem& item, F&& f) {
  for (const auto& part : item.parts) {
    for (const auto& triangle : part.mesh->positions) {
      for (const auto& v : triangle) {
        auto w = part.offset.apply({v.x, v.y, v.z});
        w.z -= item.length / 2;
        f(w);
      }
    }
  }
}

// 껍질: 높이 4 고리 (고리마다 축 위 중심점 + 둘레), 쐐기마다 사면체 3 개. 둘레는 그 높이 띠의 부품 꼭짓점을 감싼다
//   (원기둥은 8 방향 지지 거리, 종이팩은 띠의 상자 모서리 · 변 가운데 8 점)
struct Skin {
  std::vector<double> vert;
  std::vector<int> elem;
  std::array<double, 3> lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};
};

Skin make_skin(const RecyclableItem& item) {
  std::vector<srf_simulator::render::Vec3> all;
  double zmin = 1e9, zmax = -1e9;
  for_body_vertices(item, [&](const srf_simulator::render::Vec3& v) {
    all.push_back(v);
    zmin = std::min(zmin, v.z);
    zmax = std::max(zmax, v.z);
  });
  constexpr int kRings = 4;
  const bool boxy = item.category == Category::Paper;
  const int n = 8;  // 둘레 8 점 (12 점보다 물리가 덜 느리다)
  const double band = (zmax - zmin) / (kRings - 1);
  Skin s;
  for (int r = 0; r < kRings; ++r) {
    const double z = zmin + band * r;
    double bx0 = 1e9, bx1 = -1e9, by0 = 1e9, by1 = -1e9;
    std::vector<double> support(static_cast<std::size_t>(n), 0.002);
    for (const auto& v : all) {
      if (std::abs(v.z - z) > band * 0.55) continue;
      bx0 = std::min(bx0, v.x), bx1 = std::max(bx1, v.x), by0 = std::min(by0, v.y), by1 = std::max(by1, v.y);
      for (int i = 0; i < n; ++i) {
        const double a = 2 * kPi * i / n;
        support[static_cast<std::size_t>(i)] = std::max(support[static_cast<std::size_t>(i)], v.x * std::cos(a) + v.y * std::sin(a));
      }
    }
    if (bx0 > bx1) bx0 = by0 = -0.002, bx1 = by1 = 0.002;
    s.vert.insert(s.vert.end(), {boxy ? (bx0 + bx1) / 2 : 0.0, boxy ? (by0 + by1) / 2 : 0.0, z});
    for (int i = 0; i < n; ++i) {
      double x, y;
      if (boxy) {  // 모서리 · 변 가운데 (반시계)
        static constexpr int kx[8] = {1, 1, 0, -1, -1, -1, 0, 1}, ky[8] = {0, 1, 1, 1, 0, -1, -1, -1};
        x = kx[i] > 0 ? bx1 : kx[i] < 0 ? bx0 : (bx0 + bx1) / 2;
        y = ky[i] > 0 ? by1 : ky[i] < 0 ? by0 : (by0 + by1) / 2;
      } else {
        const double a = 2 * kPi * i / n;
        x = support[static_cast<std::size_t>(i)] * std::cos(a);
        y = support[static_cast<std::size_t>(i)] * std::sin(a);
      }
      s.vert.insert(s.vert.end(), {x, y, z});
    }
  }
  const int stride = n + 1;
  for (int r = 0; r + 1 < kRings; ++r) {
    for (int i = 0; i < n; ++i) {
      const int c0 = r * stride, a0 = c0 + 1 + i, b0 = c0 + 1 + (i + 1) % n;
      const int c1 = c0 + stride, a1 = a0 + stride, b1 = b0 + stride;
      s.elem.insert(s.elem.end(), {c0, a0, b0, c1, a0, b0, c1, a1, b0, c1, a1, b1});
    }
  }
  for (std::size_t i = 0; i < s.vert.size(); ++i) {
    s.lo[i % 3] = std::min(s.lo[i % 3], s.vert[i]);
    s.hi[i % 3] = std::max(s.hi[i % 3], s.vert[i]);
  }
  return s;
}

const char* kAxis = "xyz";

// 노드 변위 (disp) 를 노드 상자 [lo, hi] 안 점 (몸 기준) 에 trilinear 로 — MuJoCo 가 껍질 꼭짓점을 움직이는 보간과 같다
srf_simulator::render::Vec3 node_offset(const std::array<double, 24>& disp, const std::array<double, 3>& lo, const std::array<double, 3>& hi, const srf_simulator::render::Vec3& p) {
  const double v[3] = {p.x, p.y, p.z};
  double t[3];
  for (std::size_t a = 0; a < 3; ++a) t[a] = hi[a] - lo[a] > 1e-9 ? std::clamp((v[a] - lo[a]) / (hi[a] - lo[a]), 0.0, 1.0) : 0.5;
  srf_simulator::render::Vec3 d{0, 0, 0};
  for (int n = 0; n < 8; ++n) {
    const double w = ((n & 4) ? t[0] : 1 - t[0]) * ((n & 2) ? t[1] : 1 - t[1]) * ((n & 1) ? t[2] : 1 - t[2]);
    d.x += w * disp[static_cast<std::size_t>(n * 3)];
    d.y += w * disp[static_cast<std::size_t>(n * 3 + 1)];
    d.z += w * disp[static_cast<std::size_t>(n * 3 + 2)];
  }
  return d;
}

std::string node_name(const std::string& body, int n) {
  return body + "_n" + std::to_string(n >> 2) + std::to_string((n >> 1) & 1) + std::to_string(n & 1);
}



}  // namespace

const char* category_name(Category category) {
  switch (category) {
    case Category::Can: return "can";
    case Category::Pet: return "pet";
    case Category::Paper: return "paper";
    case Category::Unknown: return "unknown";
    case Category::Other: return "other";
  }
  return "unknown";
}

std::optional<Category> parse_category(const std::string& text) {
  for (const auto c : {Category::Can, Category::Pet, Category::Paper, Category::Unknown, Category::Other}) {
    if (text == category_name(c)) {
      return c;
    }
  }
  return std::nullopt;
}

const char* scene_name(Scene scene) {
  switch (scene) {
    case Scene::Normal: return "normal";
    case Scene::Multi: return "multi";
    case Scene::Ambiguous: return "ambiguous";
    case Scene::Absent: return "absent";
  }
  return "normal";
}

std::optional<Scene> parse_scene(const std::string& text) {
  for (const auto s : {Scene::Normal, Scene::Multi, Scene::Ambiguous, Scene::Absent}) {
    if (text == scene_name(s)) {
      return s;
    }
  }
  return std::nullopt;
}

// ---- 물품 ----

namespace {

// 3D 물리 자세 ↔ 렌더 자세
Pose pose_of(const srf_simulator::Pose3D& p) {
  mjtNum m[9];
  mju_quat2Mat(m, p.q.data());
  Pose out = Pose::translation(p.x, p.y, p.z);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) out.r[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)] = m[3 * r + c];
  }
  return out;
}

srf_simulator::Pose3D pose3d_of(const Pose& p) {
  mjtNum m[9];
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) m[3 * r + c] = p.r[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)];
  }
  srf_simulator::Pose3D out;
  out.x = p.t.x;
  out.y = p.t.y;
  out.z = p.t.z;
  mju_mat2Quat(out.q.data(), m);
  return out;
}

}  // namespace

srf_simulator::Pose3D RecyclableItem::rest_pose() const {
  const Pose base = Pose::translation(pose.x, pose.y, 0.0) * Pose::yaw(pose.theta);
  if (!lying) return pose3d_of(base * up(z + length / 2));
  const double thickness = lay_thin > 0.0 ? (std::abs(std::sin(lay_roll)) < 0.5 ? lay_thin : lay_wide) : diameter;
  return pose3d_of(base * up(z + thickness / 2) * Pose::axis_angle({0, 1, 0}, kPi / 2) * Pose::axis_angle({0, 0, 1}, lay_roll));
}

void RecyclableItem::add_body(srf_simulator::Physics& physics) const {
  mjSpec* spec = physics.spec();
  mjsBody* b = mjs_addBody(physics.world_body(), nullptr);
  mjs_setString(b->name, body.c_str());
  mjs_setString(mjs_addFreeJoint(b)->name, (body + "_free").c_str());  // 이름이 있어야 다시 컴파일할 때 자세가 옮겨진다
  // 무게: 빈 통 + 든 액체 (물 1 g/cm³). 관성은 같은 무게의 원기둥. 빈 통 무게 (인터넷 자료, 2026-12-09):
  //   캔 11 g — 250 ml 슬림 캔 몸통 8.5~9.1 g (Can-It 규격서 · 캔 업체 규격표) + 뚜껑 약 2 g
  //   PET 17 g — 250 ml 병 프리폼 8~18 g (업체 표) 의 가운데 + 스포츠 뚜껑 몇 g (뚜껑 무게 자료는 못 찾아 어림)
  //   종이팩 8.5 g — Tetra Brik Aseptic 200 Slim (빨대 구멍) 8 g (Tetra Pak CO₂ 계산기) + 빨대
  const double shell = category == Category::Can ? 0.011 : category == Category::Pet ? 0.017 : 0.0085;
  const double liquid = fill * kPi * fill_radius * fill_radius * fill_length * 1000.0;
  const double total = shell + liquid;
  const SoftSpec soft_k = soft_spec(*this);
  const double node_mass = soft_k.k > 0 ? std::min(0.0005, total * 0.02) : 0.0;  // 노드 8 개 몫 (껍질이 움직일 관성)
  const Skin skin = soft_k.k > 0 ? make_skin(*this) : Skin{};
  // 충돌 형상: 부품 메시를 모은 볼록 껍질 하나 (캔 · 페트 · 종이팩 겉모양 그대로, 찌그러진 모양 포함).
  //   무게는 부품 부피(경계 상자) 비율로 나눈다 — 관성·무게 중심은 MuJoCo 가 형상에서 계산한다
  std::vector<double> volumes(parts.size(), 0.0);
  double volume_sum = 0.0;
  for (std::size_t k = 0; k < parts.size(); ++k) {
    double lo[3] = {1e9, 1e9, 1e9}, hi[3] = {-1e9, -1e9, -1e9};
    for (const auto& triangle : parts[k].mesh->positions) {
      for (const auto& v : triangle) {
        const float xyz[3] = {v.x, v.y, v.z};
        for (int a = 0; a < 3; ++a) {
          lo[a] = std::min(lo[a], static_cast<double>(xyz[a]));
          hi[a] = std::max(hi[a], static_cast<double>(xyz[a]));
        }
      }
    }
    volumes[k] = std::max(1e-9, (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]));
    volume_sum += volumes[k];
  }
  std::vector<float> paper_all;  // 종이팩: 모든 부품 꼭짓점 (속이 찬 껍질 하나)
  for (std::size_t k = 0; k < parts.size(); ++k) {
    const auto& part = parts[k];
    std::vector<float> vertices;
    vertices.reserve(part.mesh->positions.size() * 9);
    for (const auto& triangle : part.mesh->positions) {
      for (const auto& v : triangle) {
        auto w = part.offset.apply({v.x, v.y, v.z});
        w.z -= length / 2;  // 몸 원점 = 가운데
        if (soft_k.k > 0) {  // 찌그러진 채 놓인 물품: 충돌 형상도 그 모양 (안 그러면 눌린 쪽이 바닥에서 뜬다)
          const auto d = node_offset(dent, skin.lo, skin.hi, w);
          w = {w.x + d.x, w.y + d.y, w.z + d.z};
        }
        vertices.push_back(static_cast<float>(w.x));
        vertices.push_back(static_cast<float>(w.y));
        vertices.push_back(static_cast<float>(w.z));
      }
    }
    // 부품을 다 모아 속이 찬 볼록 껍질 하나로 (무게도 그 하나에):
    //   종이팩은 판 (0.8 mm) 여러 장이라 부품마다 껍질이면 속이 빈다 — 쥐는 힘에 패드가 판을 뚫고 안에 들어가 손가락이 안쪽 벽에 걸린 채
    //   열어도 안 떨어졌다 (사용자 2026-12-14). 캔 · PET 도 srf-simulator 물건의 뚜껑 판 · 따는 금 · 점자 같은 납작한 부품은 홀로 껍질이 되지 않는다 (qhull 실패)
    {
      paper_all.insert(paper_all.end(), vertices.begin(), vertices.end());
      if (k + 1 < parts.size()) continue;
      vertices = paper_all;
      volumes[k] = volume_sum;
    }
    if (vertices.size() < 12) continue;
    const std::string mesh_name = body + "_part" + std::to_string(k);
    mjsMesh* mesh = mjs_addMesh(spec, nullptr);
    mjs_setString(mesh->name, mesh_name.c_str());
    mjs_setFloat(mesh->uservert, vertices.data(), static_cast<int>(vertices.size()));
    mjsGeom* g = mjs_addGeom(b, nullptr);
    g->type = mjGEOM_MESH;
    mjs_setString(g->meshname, mesh_name.c_str());
    // 연성: 속심 (ct 8 · ca 9) 은 환경 · 다른 물품과만, 로봇과는 껍질이 닿는다
    g->contype = soft_k.k > 0 ? 8 : srf_simulator::kEnvironmentContype;
    g->conaffinity = soft_k.k > 0 ? 1 | 8 : srf_simulator::kEnvironmentConaffinity;
    g->group = srf_simulator::kEnvironmentGroup;
    // 미끄럼 마찰 0.4: 카펫 위 물건 정지 마찰 0.36~0.45 (사무실 가구 · 바퀴 없음, NZSEE 측정) — MuJoCo 는 두 geom 중 큰 값을 쓴다 (fricmix 기본 max)
    g->friction[0] = 0.4;
    if (rolling_resistance > 0.0) {  // 구름 마찰은 condim 6 에서만 듣고 단위가 길이다 (팔 길이 = 계수 × 반지름). 없으면 누운 통이 혼자 끝없이 구른다
      g->condim = 6;
      g->friction[2] = rolling_resistance * diameter / 2;
    }
    g->solref[0] = 0.005;  // 단단한 통 (기본 0.02 는 물러서 손가락이 조이면 파고들었다가 튕겨 낸다)
    g->mass = (total - 8 * node_mass) * volumes[k] / volume_sum;
    if (soft_k.k > 0) {
      // 안 속심: 최대로 찌그러진 굵기, 로봇하고만 닿는다 (ct 16 · ca 2) — 껍질이 다 눌린 뒤 손가락 · 팔이 물품을 뚫고 들어가지 않게.
      //   바깥 속심을 이 굵기로 하면 누운 물품이 바닥에 그만큼 파묻힌다
      std::vector<float> inner = vertices;
      for (std::size_t i = 0; i + 2 < inner.size(); i += 3) {
        inner[i] *= static_cast<float>(soft_k.core);
        inner[i + 1] *= static_cast<float>(soft_k.core);
      }
      const std::string inner_name = body + "_inner" + std::to_string(k);
      mjsMesh* inner_mesh = mjs_addMesh(spec, nullptr);
      mjs_setString(inner_mesh->name, inner_name.c_str());
      mjs_setFloat(inner_mesh->uservert, inner.data(), static_cast<int>(inner.size()));
      mjsGeom* ig = mjs_addGeom(b, nullptr);
      ig->type = mjGEOM_MESH;
      mjs_setString(ig->meshname, inner_name.c_str());
      ig->contype = 16;
      ig->conaffinity = 2;
      ig->group = srf_simulator::kEnvironmentGroup;
      ig->friction[0] = 0.4;
      ig->solref[0] = 0.005;
      ig->mass = 0.0;
      ig->density = 0.0;
    }
  }
  if (soft_k.k > 0) {
    node_lo_ = skin.lo;
    node_hi_ = skin.hi;
    const double reach = std::max({-skin.lo[0], skin.hi[0], -skin.lo[1], skin.hi[1]});
    const double range = (1 - soft_k.core) * reach + 0.002;  // 속심에 닿을 만큼 + 여유
    const double armature = soft_k.k * 1e-5;                 // 2 ms 스텝에서 안 튀게 (시제품)
    mjsFlex* flex = mjs_addFlex(spec);
    mjs_setString(flex->name, (body + "_skin").c_str());
    for (int n = 0; n < 8; ++n) {
      mjsBody* node = mjs_addBody(b, nullptr);
      const std::string name = node_name(body, n);
      mjs_setString(node->name, name.c_str());
      node->pos[0] = (n & 4) ? skin.hi[0] : skin.lo[0];
      node->pos[1] = (n & 2) ? skin.hi[1] : skin.lo[1];
      node->pos[2] = (n & 1) ? skin.hi[2] : skin.lo[2];
      node->mass = node_mass;
      node->inertia[0] = node->inertia[1] = node->inertia[2] = 1e-8;
      node->explicitinertial = true;
      for (int a = 0; a < 2; ++a) {  // 굵기 방향 (x · y) 만 — 축 (z) 으로 눌리는 일은 드물고, 자유도마다 물리가 느려진다
        mjsJoint* j = mjs_addJoint(node, nullptr);
        mjs_setString(j->name, (name + kAxis[a]).c_str());  // 이름: 다시 컴파일할 때 변위가 옮겨진다
        j->type = mjJNT_SLIDE;
        j->axis[0] = j->axis[1] = j->axis[2] = 0;
        j->axis[a] = 1;
        j->stiffness = soft_k.k;
        j->damping = std::sqrt(soft_k.k * armature);
        j->armature = armature;
        j->springref = dent[static_cast<std::size_t>(n * 3 + a)];
        j->limited = mjLIMITED_TRUE;
        j->range[0] = -range;
        j->range[1] = range;
      }
      mjs_appendString(flex->nodebody, name.c_str());
    }
    flex->dim = 3;
    flex->radius = 0.001;
    flex->contype = 4;  // 로봇 (ct 2) 하고만 닿는다 — 바닥 · 물품끼리는 속심이 (바닥 접촉까지 껍질이 하면 물리가 3 배 넘게 느려졌다)
    flex->conaffinity = 2;
    flex->selfcollide = mjFLEXSELF_NONE;
    flex->internal = 0;
    flex->friction[0] = 0.4;
    flex->solref[0] = 0.005;
    flex->group = srf_simulator::kEnvironmentGroup;
    mjs_setDouble(flex->vert, skin.vert.data(), static_cast<int>(skin.vert.size()));
    mjs_setInt(flex->elem, skin.elem.data(), static_cast<int>(skin.elem.size()));
    for (std::size_t i = 0; i < skin.vert.size() / 3; ++i) mjs_appendString(flex->vertbody, body.c_str());
  }
  physics.changed();
}

void RecyclableItem::sync(const srf_simulator::Physics& physics) {
  const int id = physics.body(body);
  if (id < 0) return;
  const auto p = physics.body_pose(id);
  orientation = p.q;
  center_z = p.z;
  pose.x = p.x;
  pose.y = p.y;
  mjtNum m[9];
  mju_quat2Mat(m, p.q.data());
  const double ax = m[2], ay = m[5], az = m[8];  // 물품 축 (아래면 → 윗면) 의 월드 방향
  lying = std::abs(az) < 0.7;
  pose.theta = lying ? std::atan2(ay, ax) : std::atan2(m[3], m[0]);
  // 찌그러짐: 노드 변위를 읽고, 항복을 넘게 눌린 만큼은 스프링 기준점으로 남긴다 (MuJoCo 에 소성은 없어 qpos_spring 을 옮긴다)
  if (const SoftSpec s = soft_spec(*this); s.k > 0 && physics.model() != nullptr) {
    // const_cast: 스프링 기준점은 모델 값이다. 다시 컴파일하면 spec (처음 dent) 으로 돌아가니 모델이 바뀌면 dent 를 다시 쓴다
    auto* model = const_cast<mjModel*>(physics.model());
    if (node_model_ != model) {
      node_model_ = model;
      for (int n = 0; n < 8; ++n) {
        for (int a = 0; a < 3; ++a) {
          const int j = physics.joint(node_name(body, n) + kAxis[a]);
          const std::size_t i = static_cast<std::size_t>(n * 3 + a);
          node_qpos_[i] = j >= 0 ? model->jnt_qposadr[j] : -1;
          if (j >= 0) {
            model->qpos_spring[node_qpos_[i]] = dent[i];
            // 노드도 그 자리에서 시작 (0 에서 시작하면 처음 찌그러진 물품이 펴지면서 항복 규칙이 dent 를 지운다)
            const_cast<mjData*>(physics.data())->qpos[node_qpos_[i]] = dent[i];
          }
        }
      }
    }
    for (std::size_t i = 0; i < 24; ++i) {
      if (node_qpos_[i] < 0) continue;
      const double q = physics.data()->qpos[node_qpos_[i]];
      squash[i] = q;
      if (std::abs(q - dent[i]) > s.yield) {
        dent[i] = q - std::copysign(s.yield, q - dent[i]);
        model->qpos_spring[node_qpos_[i]] = dent[i];
      }
    }
  }
  // 아래 끝 높이: 축 방향 반길이 + 굵기 방향 반지름의 수직 성분
  z = std::max(0.0, center_z - std::abs(az) * length / 2 - std::sqrt(std::max(0.0, 1 - az * az)) * diameter / 2);
  synced = true;
}

srf_simulator::render::Pose RecyclableItem::world_pose() const {
  if (synced) return pose_of({pose.x, pose.y, center_z, orientation}) * up(-length / 2);
  const Pose base = Pose::translation(pose.x, pose.y, z) * Pose::yaw(pose.theta);
  if (!lying) {
    return base;
  }
  // 옆으로 눕힘: 물품 +z 축이 월드 x로, 바닥에 닿도록 반지름만큼 올리고 길이 중심을 원점에.
  const double thickness = lay_thin > 0.0 ? (std::abs(std::sin(lay_roll)) < 0.5 ? lay_thin : lay_wide) : diameter;
  return base * up(thickness / 2) * Pose::axis_angle({0, 1, 0}, kPi / 2) * Pose::axis_angle({0, 0, 1}, lay_roll) * up(-length / 2);
}

bool RecyclableItem::soft() const { return soft_spec(*this).k > 0; }

void RecyclableItem::add_render(std::vector<srf_simulator::render::Instance>& out, double time) const {
  (void)time;
  const Pose pose_world = world_pose();
  // 찌그러짐: 부품 메시를 노드 변위로 trilinear 로 휜다 (물리 껍질과 같은 보간). 0.2 mm 넘게 바뀌면 다시 만든다
  double most = 0.0, changed = 0.0;
  for (std::size_t i = 0; i < 24; ++i) {
    most = std::max(most, std::abs(squash[i]));
    changed = std::max(changed, std::abs(squash[i] - warped_for_[i]));
  }
  if (most < 0.0003) {
    warped_.clear();
  } else if (warped_.size() != parts.size() || changed > 0.0002) {
    warped_.clear();
    warped_for_ = squash;
    for (const auto& part : parts) {
      auto mesh = std::make_shared<srf_simulator::render::Mesh>(*part.mesh);
      const Pose back = part.offset.inverse();
      for (auto& triangle : mesh->positions) {
        for (auto& v : triangle) {
          auto b = part.offset.apply({v.x, v.y, v.z});
          b.z -= length / 2;
          const auto d = node_offset(squash, node_lo_, node_hi_, b);
          const auto w = back.apply({b.x + d.x, b.y + d.y, b.z + d.z + length / 2});
          v = {static_cast<float>(w.x), static_cast<float>(w.y), static_cast<float>(w.z)};
        }
      }
      warped_.push_back(std::move(mesh));
    }
  }
  for (std::size_t k = 0; k < parts.size(); ++k) {
    const auto& part = parts[k];
    out.push_back({k < warped_.size() ? warped_[k] : part.mesh, pose_world * part.offset, part.material, id});  // id: 학습 데이터 물체 번호
  }
  if (fill <= 0.02) return;
  const double level = fill * fill_length;  // 서 있을 때 액체 높이
  // 병이 지금 실제로 어느 쪽을 향하는지 (물리가 넘어뜨리면 lying 표시와 다를 수 있다) 병 축으로 고른다.
  //   예전엔 처음 만든 모양을 계속 써서, 서 있다 쓰러진 병은 선 5각 기둥 액체가 병 밖으로 삐져나와 보였다 (사용자 2026-12-09 truth 화면)
  const auto o = pose_world.apply({0, 0, 0});
  const auto a = pose_world.apply({0, 0, 1});
  const double ax = a.x - o.x, ay = a.y - o.y, az = a.z - o.z;
  if (held || on_robot || az > 0.7) {  // 서 있거나 들림: 병 몸통에 붙은 기둥 (병 축을 따라 찬 만큼) — 병과 같이 돈다
    auto& mesh = held || on_robot ? fill_axis_mesh_ : fill_mesh_;
    if (!mesh) mesh = srf_simulator::render::make_cylinder(fill_radius, level, 5);
    out.push_back({mesh, pose_world * Pose::translation(0, 0, fill_start + level / 2), fill_material, id});
    return;
  }
  if (az < -0.7) return;  // 거꾸로 선 병: 드물어 그리지 않는다 (shortcut: 뚜껑 쪽에 고인 액체가 없다)
  // 누움: 단면 원 (반지름 R) 의 아래쪽 깊이 d 만큼 — 수면 너비 w 의 직육면체로 근사한다. 몸통 가운데 아래쪽에, 병 축 방향으로
  const double depth = fill * 2 * fill_radius;
  if (!fill_lying_mesh_) {
    const double w = 2 * std::sqrt(std::max(1e-8, fill_radius * fill_radius - (fill_radius - depth) * (fill_radius - depth)));
    fill_lying_mesh_ = srf_simulator::render::make_box(fill_length, w, depth);
  }
  const auto c = pose_world.apply({0, 0, fill_start + fill_length / 2});  // 몸통 가운데 (월드)
  out.push_back({fill_lying_mesh_, Pose::translation(c.x, c.y, c.z - fill_radius + depth / 2) * Pose::yaw(std::atan2(ay, ax)), fill_material, id});
}

void RecyclableItem::tick(double time, double dt) {
  (void)time;
  if (!body.empty() && world != nullptr && world->physics() != nullptr) {
    // 물리가 떨어뜨린다. 여기서는 낙하만 기록한다: 손에서 놓인 높이 → 바닥(회수통 밖)에 닿으면 떨어뜨림
    if (held) {
      was_held = true;
      return;
    }
    if (was_held) {
      was_held = false;
      ++releases;
      last_release_height = z;
      fall_speed = 1.0;  // 낙하 확인 중
      if (soft()) {
        double most = 0.0, left = 0.0;
        for (std::size_t i = 0; i < 24; ++i) most = std::max(most, std::abs(squash[i])), left = std::max(left, std::abs(dent[i]));
        std::fprintf(stderr, "[recycling_world] %s 놓음: 찌그러짐 지금 %.1f mm · 남은 %.1f mm\n", body.c_str(), most * 1000, left * 1000);
      }
    }
    if (fall_speed > 0.0 && z < 0.01) {
      fall_speed = 0.0;
      const auto* recycling = dynamic_cast<const RecyclingWorld*>(world);
      if (!(recycling != nullptr && recycling->bin_containing(*this) != nullptr) && last_release_height > kDropHeight) dropped = true;
    }
    return;
  }
  if (held || on_robot) {
    was_held = was_held || held;
    velocity = {0.0, 0.0};
    return;
  }
  if (was_held) {  // 방금 그리퍼에서 놓였다
    was_held = false;
    ++releases;
    last_release_height = z;
  }
  if (z <= 0.0) {
    return;
  }
  fall_speed += kGravity * dt;  // 자유낙하. 바닥(수거함 안도 바닥 높이)에 닿으면 낙하 여부를 판정한다.
  z = std::max(0.0, z - fall_speed * dt);
  if (z == 0.0) {
    fall_speed = 0.0;
    const auto* recycling = dynamic_cast<const RecyclingWorld*>(world);
    const bool in_bin = recycling != nullptr && recycling->bin_containing(*this) != nullptr;
    if (!in_bin && last_release_height > kDropHeight) {
      dropped = true;
    }
  }
}

// ---- 월드 ----

RecyclingWorld::RecyclingWorld(srf_simulator::worlds::RecyclingFacilityLayout layout) : RecyclingFacilityWorld(std::move(layout)) {}

void RecyclingWorld::randomize(const SceneConfig& config) {
  reset_collision_counts();
  scene_ = config;
  auto& all = objects();
  for (const auto& object : all) {
    if (object && object->kind() == "recyclable") forget_item_body(static_cast<const RecyclableItem&>(*object));
  }
  all.erase(std::remove_if(all.begin(), all.end(),
                           [](const auto& object) {
                             return object && object->kind() == "recyclable";
                           }),
            all.end());
  std::mt19937 rng(config.seed);
  const int obstacles = config.obstacles >= 0 ? config.obstacles : 1 + static_cast<int>(rng() % 3);  // 박스 수 (seed 로 1~3)
  place_obstacles(obstacles, rng);

  // 1) 종류 목록
  const std::array<Category, 3> kinds{Category::Can, Category::Pet, Category::Paper};
  const auto random_kind = [&](std::optional<Category> exclude) {
    for (;;) {
      const Category c = kinds[std::uniform_int_distribution<std::size_t>(0, 2)(rng)];
      if (!exclude || c != *exclude) {
        return c;
      }
    }
  };
  std::vector<Category> list;
  const int count = std::max(config.items, 0);
  switch (config.scene) {
    case Scene::Normal:
      if (config.target) {  // 지시 대상이 정확히 하나
        list.push_back(*config.target);
        while (static_cast<int>(list.size()) < std::max(count, 1)) list.push_back(random_kind(config.target));
      } else {              // 세 종류가 다 나오게
        for (int i = 0; i < count; ++i) list.push_back(i < 3 ? kinds[static_cast<std::size_t>(i)] : random_kind({}));
      }
      break;
    case Scene::Multi: {  // 같은 종류 후보가 둘 이상
      const Category c = config.target ? *config.target : random_kind({});
      list = {c, c};
      while (static_cast<int>(list.size()) < std::max(count, 2)) list.push_back(random_kind({}));
      break;
    }
    case Scene::Ambiguous:  // 불확실 물품은 없앴다 (대상 지정이 없는 일반 배치와 같다)
      while (static_cast<int>(list.size()) < std::max(count, 1)) list.push_back(random_kind(config.target));
      break;
    case Scene::Absent:  // 대상이 없음 (대상 지정 없으면 작업 영역이 빈다)
      if (config.target) {
        for (int i = 0; i < count; ++i) list.push_back(random_kind(config.target));
      }
      break;
  }
  std::shuffle(list.begin(), list.end(), rng);
  next_item_id_ = 1;
  place_items(list, rng);
}

void RecyclingWorld::forget_item_body(const RecyclableItem& item) {
  auto& physics = *this->physics();
  if (item.body.empty()) return;
  // 껍질 (flex) 이 노드 몸 이름을 가리키니 몸보다 먼저 지운다
  if (mjsElement* skin = mjs_findElement(physics.spec(), mjOBJ_FLEX, (item.body + "_skin").c_str())) mjs_delete(skin);
  if (mjsBody* b = mjs_findBody(physics.spec(), item.body.c_str())) mjs_detachBody(physics.spec(), b);  // 몸은 detach 로 지운다
  for (std::size_t k = 0;; ++k) {  // 부품 메시도 (연성이면 안 속심 메시까지)
    mjsElement* mesh = mjs_findElement(physics.spec(), mjOBJ_MESH, (item.body + "_part" + std::to_string(k)).c_str());
    if (mesh == nullptr) break;
    mjs_delete(mesh);
    if (mjsElement* inner = mjs_findElement(physics.spec(), mjOBJ_MESH, (item.body + "_inner" + std::to_string(k)).c_str())) mjs_delete(inner);
  }
  physics.changed();
}

void RecyclingWorld::place_item_body(RecyclableItem& item) {
  auto& physics = *this->physics();
  if (item.body.empty()) {
    item.body = "item" + std::to_string(item.id) + "_" + std::to_string(next_item_body_++);
    item.add_body(physics);
  }
  std::string error;
  if (!physics.compile(error)) {
    std::fprintf(stderr, "[recycling_world] MuJoCo 컴파일 실패: %s\n", error.c_str());
    return;
  }
  physics.place(item.body, item.rest_pose());
  item.sync(physics);
}

RecyclableItem* RecyclingWorld::find_item(int id) {
  for (auto& object : objects()) {
    if (object && object->kind() == "recyclable") {
      auto* item = static_cast<RecyclableItem*>(object.get());
      if (item->id == id) return item;
    }
  }
  return nullptr;
}

bool RecyclingWorld::move_item(int id, double x, double y) {
  RecyclableItem* item = find_item(id);
  if (!item || item->held || item->on_robot) return false;
  item->pose.x = x;
  item->pose.y = y;
  item->z = 0.0;  // 놓은 자리의 바닥에 선다 (옛 높이가 남아 떠 있지 않게)
  item->velocity = {0.0, 0.0};
  place_item_body(*item);
  return true;
}

bool RecyclingWorld::lift_item(int id, double z, bool hold) {
  RecyclableItem* item = find_item(id);
  if (!item || item->on_robot || (item->held && !manual_hold_.count(id))) return false;  // 로봇 그리퍼가 든 것은 안 건드린다
  item->z = std::clamp(z, 0.0, 0.6);
  item->velocity = {0.0, 0.0};
  // 물리에서는 그 높이에 놓으면 곧 떨어진다 (손으로 띄워 두는 것은 없다)
  (void)hold;
  manual_hold_.erase(id);
  place_item_body(*item);
  return true;
}

bool RecyclingWorld::rotate_item(int id, double yaw) {
  RecyclableItem* item = find_item(id);
  if (!item || (item->held && !manual_hold_.count(id)) || item->on_robot) return false;
  item->pose.theta = yaw;
  item->z = 0.0;
  place_item_body(*item);
  return true;
}

bool RecyclingWorld::tip_item(int id, bool lying) {
  RecyclableItem* item = find_item(id);
  if (!item || !item->can_lie || item->on_robot || (item->held && !manual_hold_.count(id))) return false;
  item->lying = lying;
  // 서 있을 때와 누웠을 때 몸이 차지하는 반지름·높이 (place_items 와 같은 식)
  const double thickness = item->lay_thin > 0.0 ? (std::abs(std::sin(item->lay_roll)) < 0.5 ? item->lay_thin : item->lay_wide) : item->diameter;
  item->radius = lying ? item->length / 2 : item->diameter / 2 * std::sqrt(2.0) * 0.85;
  item->height = lying ? thickness : item->length;
  item->z = 0.0;
  item->velocity = {0.0, 0.0};
  place_item_body(*item);
  return true;
}

bool RecyclingWorld::remove_item(int id) {
  auto& list = objects();
  for (auto it = list.begin(); it != list.end(); ++it) {
    if (*it && (*it)->kind() == "recyclable" && static_cast<RecyclableItem*>(it->get())->id == id) {
      if (((*it)->held && !manual_hold_.count(id)) || (*it)->on_robot) return false;
      manual_hold_.erase(id);
      forget_item_body(*static_cast<RecyclableItem*>(it->get()));
      list.erase(it);
      return true;
    }
  }
  return false;
}

int RecyclingWorld::add_item(Category category, double x, double y) {
  const std::size_t before = items().size();
  std::mt19937 rng(static_cast<std::uint32_t>(next_item_id_) * 2654435761u);
  place_items({category}, rng);  // 모양·크기를 만든다 (자리는 곧 옮긴다)
  if (items().size() == before) return 0;
  const int id = next_item_id_ - 1;
  if (!move_item(id, x, y)) return 0;
  return id;
}

void RecyclingWorld::place_items(const std::vector<Category>& list, std::mt19937& rng) {
  // 미로 작업 영역 안 임의 위치·방향 (이미 있는 물품·서로 겹치지 않게)
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  const auto& area = layout().work_area;
  std::vector<std::pair<double, double>> placed;
  std::vector<double> radii;
  for (const auto* item : items()) {
    if (area.contains(item->pose.x, item->pose.y) && !item->held) {
      placed.emplace_back(item->pose.x, item->pose.y);
      radii.push_back(item->radius);
    }
  }
  for (const Category category : list) {
    auto item = std::make_unique<RecyclableItem>();
    item->rolling_resistance = scene_.rolling_resistance;
    item->id = next_item_id_++;
    item->category = category;
    build_item(*item, rng);
    // 찌그러진 채 놓인 물품 (연성 물품의 30 %): 아무 방향으로 눌려 납작해진 모양을 MuJoCo 노드 기준점 (dent) 으로 준다 — 카메라 · 학습 데이터에도 나온다.
    //   이미 찌그러진 모양으로 만든 변형 (variant crushed) 은 빼고, 물품 번호로 난수를 따로 뽑아 같은 시드면 배치는 그대로다
    if (const SoftSpec s = soft_spec(*item); s.k > 0 && item->variant.find("crushed") == std::string::npos) {
      std::mt19937 local(static_cast<std::uint32_t>(item->id) * 2654435761U + 12345U);
      if (unit(local) < 0.3) {
        const double phi = unit(local) * 2 * kPi, cx = std::cos(phi), cy = std::sin(phi);
        const double most = (1 - s.core) * item->diameter / 2 * 0.9;
        for (int k = 0; k < 2; ++k) {  // 아래 · 위 모서리마다 눌린 양이 다르다 (한쪽 끝이 더 찌그러짐)
          const double amount = most * (0.3 + 0.7 * unit(local));
          for (int n = k; n < 8; n += 2) {
            const double sx = (n & 4) ? 1.0 : -1.0, sy = (n & 2) ? 1.0 : -1.0;
            const double along = (sx * cx + sy * cy) / std::sqrt(2.0);  // 이 모서리가 누르는 방향 쪽에 얼마나 있나 (-1..1)
            item->dent[static_cast<std::size_t>(n * 3)] = -along * cx * amount;
            item->dent[static_cast<std::size_t>(n * 3 + 1)] = -along * cy * amount;
          }
        }
        item->squash = item->dent;
      }
    }
    item->lying = item->can_lie && unit(rng) < scene_.lying_ratio;
    if (item->lying && item->lay_thin > 0.0) item->lay_roll = static_cast<int>(unit(rng) * 4.0) * kPi / 2;  // 우유팩: 네 면 중 아무 면으로
    if (item->lying && item->lay_thin <= 0.0) item->lay_roll = unit(rng) * 2 * kPi;  // 캔·페트: 긴 축을 아무 각도로 굴러 있다 (라벨이 보이는 면이 매번 다르다)
    const double lying_thickness = item->lay_thin > 0.0 ? (std::abs(std::sin(item->lay_roll)) < 0.5 ? item->lay_thin : item->lay_wide) : item->diameter;
    item->radius = item->lying ? item->length / 2 : item->diameter / 2 * std::sqrt(2.0) * 0.85;
    item->height = item->lying ? lying_thickness : item->length;
    item->mass = 0.05;
    item->friction = 0.5;
    item->movable = true;
    item->graspable = true;
    item->sides = 24;
    const auto& main_color = item->parts[item->parts.size() > 1 ? 1 : 0].material.color;
    item->color = {main_color[0], main_color[1], main_color[2]};
    srf_engine::msgs::Pose2D pose;
    bool ok = false;
    for (int attempt = 0; attempt < 400 && !ok; ++attempt) {
      pose.x = area.min_x + item->radius + 0.02 + unit(rng) * (area.max_x - area.min_x - 2 * (item->radius + 0.02));
      pose.y = area.min_y + item->radius + 0.02 + unit(rng) * (area.max_y - area.min_y - 2 * (item->radius + 0.02));
      pose.theta = (unit(rng) * 2 - 1) * kPi;
      // 벽·기둥에서 로봇 몸이 들어올 만큼 떨어지고, 출발 구역·수거함 앞은 비운다
      ok = layout().wall_clearance(pose.x, pose.y) > item->radius + 0.12 && !layout().robot_cell.contains(pose.x, pose.y, -0.10) &&
           clear_of_robot(pose.x, pose.y, 0.35);
      for (const auto& bin : layout().bins) {
        ok = ok && std::hypot(pose.x - bin.x, pose.y - bin.y) > 0.35;
      }
      for (const auto& o : obstacles()) {  // 상자 가장자리에서 떨어진다
        ok = ok && o.distance(pose.x, pose.y) > item->radius + 0.08;
      }
      if (!ok) continue;
      for (std::size_t i = 0; i < placed.size(); ++i) {
        if (std::hypot(pose.x - placed[i].first, pose.y - placed[i].second) < radii[i] + item->radius + 0.03) {
          ok = false;
          break;
        }
      }
    }
    if (!ok) {
      std::fprintf(stderr, "[recycling] 물품 %d를 놓을 자리가 없다 (작업 영역이 좁다)\n", item->id);
      continue;
    }
    placed.emplace_back(pose.x, pose.y);
    radii.push_back(item->radius);
    auto* added = static_cast<RecyclableItem*>(add(std::move(item), pose));
    place_item_body(*added);
  }
}

// ---- 수거함 상태 ----

int RecyclingWorld::count_in(const srf_simulator::worlds::BinSpec& bin) const {
  int n = 0;
  for (const auto* item : items()) {
    n += bin_containing(*item) == &bin ? 1 : 0;
  }
  return n;
}

std::vector<RecyclingWorld::BinStatus> RecyclingWorld::bin_status() const {
  std::vector<BinStatus> out;
  for (const auto& bin : layout().bins) {
    BinStatus status;
    status.category = bin_category(bin);
    status.count = count_in(bin);
    status.capacity = scene_.bin_capacity;
    status.full = status.count >= scene_.bin_capacity;
    out.push_back(status);
  }
  return out;
}

std::vector<const RecyclableItem*> RecyclingWorld::items() const {
  std::vector<const RecyclableItem*> out;
  for (const auto& object : objects()) {
    if (const auto* item = dynamic_cast<const RecyclableItem*>(object.get())) {
      out.push_back(item);
    }
  }
  return out;
}

const srf_simulator::worlds::BinSpec* RecyclingWorld::bin_containing(const RecyclableItem& item) const {
  if (item.held || item.on_robot) {
    return nullptr;  // 그리퍼에서 완전히 분리돼야 한다
  }
  for (const auto& bin : layout().bins) {
    if (bin.inner().contains(item.pose.x, item.pose.y, 0.01) && item.z < bin.height) {
      return &bin;
    }
  }
  return nullptr;
}

std::string RecyclingWorld::truth_json(double time) const {
  std::ostringstream out;
  int correct = 0, wrong = 0, dropped = 0, remaining = 0, held = 0;
  out << "{\"time\":" << fixed(time, 3) << ",\"seed\":" << scene_.seed << ",\"scene\":\"" << scene_name(scene_.scene)
      << "\",\"target\":" << (scene_.target ? std::string("\"") + category_name(*scene_.target) + "\"" : "null")
      << ",\"items\":[";
  std::string robot_json = "null";
  for (const auto& object : objects()) {  // 진단용: 로봇의 진짜 자세 (학습·검증에서 위치 추정 오차를 잴 때)
    if (object && object->kind() == "waffle_pi_arm") {
      robot_json = "{\"x\":" + fixed(object->pose.x, 4) + ",\"y\":" + fixed(object->pose.y, 4) + ",\"yaw\":" + fixed(object->pose.theta, 4) + "}";
    }
  }
  bool first = true;
  for (const auto* item : items()) {
    const srf_simulator::worlds::BinSpec* bin = bin_containing(*item);
    const std::string state = item->held ? "held" : item->on_robot ? "on_robot" : bin ? "bin"
                              : layout().work_area.contains(item->pose.x, item->pose.y) ? "work_area" : "floor";
    if (bin) {
      (bin_category(*bin) == item->category ? correct : wrong) += 1;
    } else if (item->held || item->on_robot) {
      ++held;
    } else {
      ++remaining;
    }
    dropped += item->dropped ? 1 : 0;
    out << (first ? "" : ",") << "{\"id\":" << item->id << ",\"category\":\"" << category_name(item->category)
        << "\",\"variant\":\"" << item->variant << "\",\"x\":" << fixed(item->pose.x, 4)
        << ",\"y\":" << fixed(item->pose.y, 4) << ",\"z\":" << fixed(item->z, 4)
        << ",\"yaw\":" << fixed(item->pose.theta, 3) << ",\"lying\":" << (item->lying ? "true" : "false")
        << ",\"state\":\"" << state << "\",\"bin\":"
        << (bin ? std::string("\"") + category_name(bin_category(*bin)) + "\"" : "null") << ",\"correct\":"
        << (bin ? (bin_category(*bin) == item->category ? "true" : "false") : "null") << ",\"bin_error_mm\":"
        << (bin ? fixed(std::hypot(item->pose.x - bin->x, item->pose.y - bin->y) * 1000.0, 1) : "null")
        << ",\"dropped\":" << (item->dropped ? "true" : "false") << ",\"releases\":" << item->releases << "}";
    first = false;
  }
  out << "],\"obstacles\":[";
  for (std::size_t i = 0; i < obstacles().size(); ++i) {
    out << (i ? "," : "") << "{\"i\":" << i << ",\"x\":" << fixed(obstacles()[i].x, 4) << ",\"y\":" << fixed(obstacles()[i].y, 4)
        << ",\"yaw\":" << fixed(obstacles()[i].yaw, 4) << "}";
  }
  out << "],\"robot\":" << robot_json << ",\"summary\":{\"collisions\":" << obstacle_collisions() + wall_collisions() << ",\"box_collisions\":" << obstacle_collisions()
      << ",\"wall_collisions\":" << wall_collisions() << ",\"total\":" << items().size() << ",\"correct\":" << correct << ",\"wrong\":" << wrong
      << ",\"dropped\":" << dropped << ",\"held\":" << held << ",\"remaining\":" << remaining << "}";
  // 수거함 채움 (--bin-capacity 기준)
  out << ",\"bins\":[";
  bool first_bin = true;
  for (const auto& status : bin_status()) {
    out << (first_bin ? "" : ",") << "{\"bin\":\"" << category_name(status.category) << "\",\"count\":" << status.count
        << ",\"capacity\":" << status.capacity << ",\"full\":" << (status.full ? "true" : "false") << "}";
    first_bin = false;
  }
  out << "]}";
  return out.str();
}

srf_engine::msgs::MapMarkers RecyclingWorld::default_markers() const {
  using srf_engine::msgs::MapMarker;
  using srf_engine::msgs::MapZone;
  srf_engine::msgs::MapMarkers m;
  const auto marker = [&](const std::string& name, const std::string& kind, double x, double y, double z, double yaw,
                          srf_engine::msgs::Vector3 scale, std::vector<srf_engine::msgs::KeyValue> properties) {
    MapMarker item;
    item.name = name;
    item.kind = kind;
    item.pose.position = {x, y, z};
    item.pose.orientation = {0, 0, std::sin(yaw / 2), std::cos(yaw / 2)};
    item.scale = scale;
    item.properties = std::move(properties);
    m.markers.push_back(item);
  };
  const auto rect = [&](const std::string& name, const std::string& kind, const srf_simulator::worlds::Rect& r,
                        std::vector<srf_engine::msgs::KeyValue> properties) {
    MapZone zone;
    zone.name = name;
    zone.kind = kind;
    zone.polygon = {{r.min_x, r.min_y, 0}, {r.max_x, r.min_y, 0}, {r.max_x, r.max_y, 0}, {r.min_x, r.max_y, 0}};
    zone.properties = std::move(properties);
    m.zones.push_back(zone);
  };
  const auto& L = layout();
  marker("robot_home", "home", L.robot_start.x, L.robot_start.y, 0, L.robot_start.theta, {}, {{"role", "start"}});
  const auto& w = L.work_area;
  marker("work_mat", "pick", w.center_x(), w.center_y(), 0.002, 0, {w.max_x - w.min_x, w.max_y - w.min_y, 0},
         {{"role", "scatter_area"}});
  marker("work_mat_approach", "waypoint", L.work_approach.x, L.work_approach.y, 0, L.work_approach.theta, {}, {{"for", "work_mat"}});
  for (const auto& bin : L.bins) {
    const std::string& c = bin.name;
    // 자세 = 상자 가운데 (크기의 반씩 위아래) — 윗면 높이를 넣으면 라벨 상자가 통 위 허공까지 반 칸 올라간다
    marker("bin_" + c, "drop", bin.x, bin.y, bin.height / 2, 0, {bin.inner_x, bin.inner_y, bin.height},
           {{"category", c}, {"capacity", std::to_string(scene_.bin_capacity)}});
    // bin_<종류>_approach 는 적지 않는다: coordinator 가 통 위치에서 계산한다 (통 앞면에서 로봇 앞끝이 5 cm)
  }
  for (const auto& tag : L.tags) {  // AprilTag (tag36h11): 수거함 안쪽 뒷벽
    marker("tag_" + std::to_string(tag.id), "tag", tag.x, tag.y, tag.z, tag.yaw,
           {tag.size, tag.size, 0}, {{"family", "tag36h11"}, {"id", std::to_string(tag.id)}});
  }
  rect("robot_cell", "info", L.robot_cell, {});
  m.zones.back().owner = "robot";
  rect("bins_slow", "speed", {L.bins.front().x - 0.45, L.bins.front().y - 0.3, L.bins.back().x + 0.1, L.bins.back().y + 0.3},
       {{"speed_limit", "0.10"}});
  return m;
}

void RecyclingWorld::add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool opaque) const {
  RecyclingFacilityWorld::add_render_instances(out, opaque);  // 미로 · 수거함 · 박스 (시설)
  const std::size_t items_from = out.size();
  for (const auto& object : objects()) {
    if (const auto* visual = dynamic_cast<const VisualObject*>(object.get())) {
      visual->add_render(out, time());
    }
  }
  if (opaque) make_opaque(out, items_from);  // 3D truth 뷰: 물품의 투명 재질도 불투명하게
}

}  // namespace rl_recycling::sim
