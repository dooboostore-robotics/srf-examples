#pragma once
// 깊이 한 장에서 바닥을 찾아 카메라의 높이 · 기울기를 잰다 — 지도의 바닥은 시작 자세로 정해지므로 손에 든 채 어떤 자세로 켜도 되게.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <random>
#include <vector>

namespace rgbd_slam {

struct FloorPose {
  double height = 0.0;               // 카메라 높이 (m)
  double roll = 0.0, pitch = 0.0;    // camera_joint 의 rpy (rad): pitch + = 아래로 숙임
  double share = 0.0;                // 바닥에 든 점의 비율
};

// depth: 16UC1 mm, 화각 (deg) 으로 핀홀. 바닥 = 그 아래에 점이 거의 없는 (3 % 미만) 넓은 평면. 못 찾으면 nullopt
inline std::optional<FloorPose> measure_floor(const std::vector<std::uint16_t>& depth, int width, int height, double hfov_deg, double vfov_deg) {
  using V = std::array<double, 3>;  // 광학 프레임: x 오른쪽 · y 아래 · z 앞
  constexpr double kRad = 3.14159265358979323846 / 180.0;
  const double tx = std::tan(hfov_deg * kRad / 2.0), ty = std::tan(vfov_deg * kRad / 2.0);
  std::vector<V> points;
  for (int v = 0; v < height; v += 6)
    for (int u = 0; u < width; u += 6) {
      const double z = depth[static_cast<std::size_t>(v) * static_cast<std::size_t>(width) + static_cast<std::size_t>(u)] / 1000.0;
      if (z > 0.3 && z < 4.0) points.push_back({z * tx * (2.0 * (u + 0.5) / width - 1.0), z * ty * (2.0 * (v + 0.5) / height - 1.0), z});
    }
  if (points.size() < 300) return std::nullopt;
  const auto dot = [](const V& a, const V& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
  const auto width_of = [](const V& p) { return 0.015 + 0.01 * p[2] * p[2]; };  // 깊이 잡음은 거리² 로 는다
  std::mt19937 rng(1);
  std::uniform_int_distribution<std::size_t> pick(0, points.size() - 1);
  V down{};
  double camera_height = 0.0;
  std::size_t most = points.size() / 10;  // 보이는 점의 10 % 는 바닥이어야 한다 (실물: 2 % 짜리 엉뚱한 면을 바닥으로 본 일이 있다)
  for (int attempt = 0; attempt < 600; ++attempt) {
    const V &a = points[pick(rng)], &b = points[pick(rng)], &c = points[pick(rng)];
    const V e{b[0] - a[0], b[1] - a[1], b[2] - a[2]}, f{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    V n{e[1] * f[2] - e[2] * f[1], e[2] * f[0] - e[0] * f[2], e[0] * f[1] - e[1] * f[0]};
    const double length = std::sqrt(dot(n, n)) * (n[1] < 0.0 ? -1.0 : 1.0);
    if (std::abs(length) < 1e-4) continue;
    for (double& x : n) x /= length;
    const double h = dot(n, a);
    if (n[1] < 0.5 || std::abs(n[0]) > 0.42 || h < 0.9 || h > 2.2) continue;  // 60° 넘게 숙였거나 옆으로 25° 넘게 기울었거나 손에 든 높이가 아니다 (그 아래는 책상 면일 때가 많다 — 실물 녹화에서 0.64–0.88 m)
    std::size_t on = 0, below = 0;
    for (const V& p : points) {
      const double d = dot(n, p) - h;
      on += std::abs(d) < width_of(p), below += d > 0.05 + 3.0 * width_of(p);
    }
    if (on > most && below * 100 < points.size() * 3) most = on, down = n, camera_height = h;
  }
  if (camera_height <= 0.0) return std::nullopt;
  // 그 평면의 점들로 다시 맞춘다: q·p = 1 (q = n / h) 의 최소 제곱. 폭을 줄여 가며 — 벽 밑동 · 책상 다리가 섞여 기울지 않게
  for (const double narrow : {1.0, 0.6, 0.4, 0.3, 0.3}) {
    double A[3][4] = {};
    for (const V& p : points) {
      if (std::abs(dot(down, p) - camera_height) > narrow * width_of(p)) continue;
      const double w = 1.0 / (1.0 + p[2] * p[2] * p[2] * p[2]);  // 먼 점은 거칠다
      for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) A[i][j] += w * p[i] * p[j];
        A[i][3] += w * p[i];
      }
    }
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        if (i != j) {
          const double q = A[j][i] / A[i][i];
          for (int k = 0; k < 4; ++k) A[j][k] -= q * A[i][k];
        }
    const V q{A[0][3] / A[0][0], A[1][3] / A[1][1], A[2][3] / A[2][2]};
    const double norm = std::sqrt(dot(q, q));
    if (!(norm > 0.0) || !std::isfinite(norm)) return std::nullopt;
    camera_height = 1.0 / norm;
    for (std::size_t i = 0; i < 3; ++i) down[i] = q[i] / norm;
  }
  // camera_link (x 앞 · y 왼쪽 · z 위) 에서 본 아래 = (n.z, -n.x, -n.y) = (sin p, -cos p sin r, -cos p cos r)
  return FloorPose{camera_height, std::atan2(down[0], down[1]), std::asin(std::clamp(down[2], -1.0, 1.0)), static_cast<double>(most) / static_cast<double>(points.size())};
}

}  // namespace rgbd_slam
