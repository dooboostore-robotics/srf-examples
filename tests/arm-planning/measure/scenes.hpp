#pragma once
// 팔 앞의 장면 셋 (상자 · 벽 · 선반) 과 빈 방 (empty), seed 마다 자리가 다르다. 치수는 설계 보고서의 C-space 계산과 같다 (link1 좌표 → 바닥 좌표)
#include <array>
#include <cmath>
#include <random>
#include <string>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"

namespace arm_planning {

namespace render = srf_simulator::render;

constexpr double kLink1X = -0.092, kLink1Z = 0.101;  // base_footprint → link1

struct Box {
  std::array<double, 3> center, half;
  [[nodiscard]] bool contains(const render::Vec3& p) const { return std::abs(p.x - center[0]) <= half[0] && std::abs(p.y - center[1]) <= half[1] && std::abs(p.z - center[2]) <= half[2]; }
};

struct Scene {
  std::vector<Box> obstacles;  // 팔 앞의 것만 (진실)
  std::array<double, 3> goal_low{}, goal_high{};  // 장애물 뒤 · 선반 사이의 손끝 목표
  std::vector<render::Instance> instances;        // 바닥 · 방 벽까지
  [[nodiscard]] bool near(const render::Vec3& p, double margin) const {
    if (p.z < margin) return true;
    for (auto b : obstacles) {
      for (double& h : b.half) h += margin;
      if (b.contains(p)) return true;
    }
    return false;
  }
  [[nodiscard]] bool hits(const render::Vec3& p) const {
    if (p.z < 0.0) return true;
    for (const auto& b : obstacles)
      if (b.contains(p)) return true;
    return false;
  }
};

inline void add_box(Scene& s, const Box& b, render::Color color) {
  s.instances.push_back({render::make_box(2 * b.half[0], 2 * b.half[1], 2 * b.half[2]), render::Pose::translation(b.center[0], b.center[1], b.center[2]), render::solid(color), -1, nullptr});
}

inline Scene make_scene(const std::string& kind, unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> ux(0.17, 0.21), uy(-0.06, 0.06);
  const double x = ux(rng) + kLink1X, y = uy(rng);
  Scene s;
  if (kind == "box") s.obstacles = {{{x, y, 0.09}, {0.03, 0.05, 0.09}}};
  else if (kind == "wall") s.obstacles = {{{x, y, kLink1Z}, {0.01, 0.12, 0.10}}};
  else if (kind == "shelf") s.obstacles = {{{x + 0.12, y, kLink1Z + 0.16}, {0.12, 0.2, 0.008}}, {{x + 0.12, y, kLink1Z - 0.03}, {0.12, 0.2, 0.008}}};
  const double zl = kind == "shelf" ? 0.03 : -0.05, zh = kind == "shelf" ? 0.10 : 0.08;
  s.goal_low = {x + 0.07, y - 0.05, kLink1Z + zl}, s.goal_high = {x + 0.13, y + 0.05, kLink1Z + zh};
  const auto add = [&s](const Box& b, render::Color color) { add_box(s, b, color); };
  for (const auto& b : s.obstacles) add(b, {0.75F, 0.55F, 0.35F});
  add({{0, 0, -0.05}, {4, 4, 0.05}}, {0.6F, 0.6F, 0.58F});  // 바닥
  for (const double side : {-1.0, 1.0}) add({{side * 2.5, 0, 1.2}, {0.05, 2.5, 1.2}}, {0.85F, 0.85F, 0.8F}), add({{0, side * 2.5, 1.2}, {2.5, 0.05, 1.2}}, {0.8F, 0.85F, 0.85F});  // 방 5 x 5 m
  return s;
}

}  // namespace arm_planning
