#pragma once

// 한쪽이 트인 상자 (뒷벽 + 양 옆벽) 의 자리를 2D 스캔으로 잰다: 상자 모형을 스캔 점에 맞춘다. 계산만 — 노드 없이 시험한다.
//   상자 크기 · 예상 자리 · 찾는 범위는 부르는 쪽이 준다. 로봇 모양 · 라이다 높이 · 무슨 상자인지는 모른다 — 스캔 평면이 세 벽을 지나면 된다.
//   지도 마커 + 위치 추정으로만 다가가면 그 오차가 그대로 남는다. 벽에 붙은 상자 · 뒤의 긴 벽 · 상자 위로 지나간 스캔을 겪고 고른 규칙이다
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace srf_recycling_ws {

struct OpenBoxShape {  // 상자 안쪽 (m): depth = 트인 쪽에서 뒷벽까지, width = 두 옆벽 사이
  double depth = 0.0, width = 0.0;
};

struct OpenBoxPose {
  srf_engine::msgs::Point center;  // 안쪽 가운데
  double facing = 0.0;             // 트인 쪽 (입구) 이 보는 방향 (rad)
};

struct OpenBoxFit {
  OpenBoxPose pose;
  int back = 0, left = 0, right = 0;  // 벽마다 맞은 점 수
};

// 기본값은 거리 잡음 수 mm 의 2D 라이다 · 예상 자리 오차 20 cm · 16° 까지를 가정한 것. 다른 센서 · 위치 추정이면 부르는 쪽이 바꾼다
struct OpenBoxFitOptions {
  double max_shift = 0.20;     // m, 예상 자리에서 이만큼까지 찾는다
  double max_turn_deg = 16.0;  // 예상 방향에서 이만큼까지
  double on_wall = 0.015;      // m, 벽에서 이 안이면 그 벽의 점 (거리 잡음보다 크게)
  double near_wall = 0.03;     // m, 이 안은 "통과했다 · 상자 안에 있다" 로 세지 않는다 (벽 두께 · 잡음)
  double wall_end = 0.01;      // m, 벽 끝을 스친 빔은 통과로 세지 않는다
  double around = 0.12;        // m, 찾는 창 밖 이만큼까지의 점만 본다
  int back_cap = 8;            // 뒷벽 점은 여기까지만 온전히 센다 — 뒤의 긴 벽이 뒷벽 행세를 못 하게
  double back_extra = 0.1;     // 그 위 뒷벽 점 하나의 점수 (방향은 뒷벽이 정한다)
  double through_penalty = 2.0;  // 빔이 모형 벽을 지나 뒤에 닿았다 = 그 자리에 벽이 없다
  double inside_penalty = 1.0;   // 빈 상자 안에 점이 있다
  int min_points = 8, min_back = 4, min_side = 2, one_side = 3;  // 벽에 맞은 점 수가 이보다 적으면 모른다
  double ambiguous = 2.0;      // 4 cm 넘게 떨어진 다른 자리의 점수가 이만큼 안으로 따라오면 모른다
};

namespace open_box_fit_detail {

constexpr double kGrid = 0.02;     // m, 첫 격자
constexpr int kTurnStepDeg = 2;    // 첫 격자의 방향 간격

struct Beam {
  double s, t;    // 닿은 점: s = 입구 쪽 +, t = 입구를 보고 선 통의 왼쪽 +
  double os, ot;  // 라이다
};

struct Wall {
  double distance;
  int which;  // 0 뒷벽, 1 왼쪽, 2 오른쪽
};

struct Frame {  // 예상 자리에서 (a, b) 옮기고 turn 만큼 돌린 통
  double a = 0.0, b = 0.0, turn = 0.0;
  [[nodiscard]] Beam apply(const Beam& p) const {
    const double c = std::cos(turn), s = std::sin(turn);
    return {c * (p.s - a) + s * (p.t - b), -s * (p.s - a) + c * (p.t - b), c * (p.os - a) + s * (p.ot - b), -s * (p.os - a) + c * (p.ot - b)};
  }
};

inline Wall nearest_wall(const Beam& p, double hd, double hw) {
  const double beyond = std::max(std::abs(p.s) - hd, 0.0);
  const std::array<double, 3> d{std::hypot(p.s + hd, std::max(std::abs(p.t) - hw, 0.0)), std::hypot(p.t - hw, beyond), std::hypot(p.t + hw, beyond)};
  const int which = static_cast<int>(std::min_element(d.begin(), d.end()) - d.begin());
  return {d[static_cast<std::size_t>(which)], which};
}

inline bool through_wall(const Beam& p, double hd, double hw, const OpenBoxFitOptions& o) {
  const double ds = p.s - p.os, dt = p.t - p.ot;
  const double end = 1.0 - o.near_wall / std::max(std::hypot(ds, dt), 1e-9);
  const auto hits = [&](double u, double along, double low, double high) { return u > 0.0 && u < end && along >= low && along <= high; };
  if (std::abs(ds) > 1e-9)
    if (const double u = (-hd - p.os) / ds; hits(u, p.ot + u * dt, -hw + o.wall_end, hw - o.wall_end)) return true;
  if (std::abs(dt) > 1e-9)
    for (const double side : {hw, -hw})
      if (const double u = (side - p.ot) / dt; hits(u, p.os + u * ds, -hd + o.wall_end, hd - o.wall_end)) return true;
  return false;
}

inline double score(const std::vector<Beam>& beams, const Frame& f, double hd, double hw, const OpenBoxFitOptions& o) {
  int back = 0, side = 0;
  double close = 0.0, penalty = 0.0;
  for (const auto& beam : beams) {
    const auto p = f.apply(beam);
    const auto wall = nearest_wall(p, hd, hw);
    if (wall.distance <= o.on_wall) {
      ++(wall.which == 0 ? back : side);
      close += 1.0 - wall.distance / o.on_wall;  // 점 수가 같으면 더 가까운 쪽
    }
    if (wall.distance > o.near_wall && through_wall(p, hd, hw, o)) penalty += o.through_penalty;
    if (p.s > -hd + o.near_wall && p.s < hd && std::abs(p.t) < hw - o.near_wall) penalty += o.inside_penalty;
  }
  return std::min(back, o.back_cap) + o.back_extra * std::max(back - o.back_cap, 0) + side + 1e-3 * close - penalty;
}

// 고른 격자 자리에서 벽마다 맞은 점을 그 벽에 붙인다 (점 · 선 최소제곱)
inline Frame refine(const std::vector<Beam>& beams, const Frame& start, double hd, double hw, const OpenBoxFitOptions& o) {
  Frame f = start;
  for (int iteration = 0; iteration < 8; ++iteration) {
    std::array<std::array<double, 4>, 3> m{};  // 정규 방정식 [JtJ | -Jtr]
    int used = 0;
    const double c = std::cos(f.turn), s = std::sin(f.turn);
    for (const auto& beam : beams) {
      const auto p = f.apply(beam);
      const auto wall = nearest_wall(p, hd, hw);
      if (wall.distance > 1.5 * o.on_wall) continue;
      ++used;
      const double r = wall.which == 0 ? p.s + hd : wall.which == 1 ? p.t - hw : p.t + hw;
      const std::array<double, 3> j = wall.which == 0 ? std::array<double, 3>{-c, -s, p.t} : std::array<double, 3>{s, -c, -p.s};
      for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) m[row][column] += j[row] * j[column];
        m[row][3] -= j[row] * r;
      }
    }
    if (used < o.min_points) break;
    for (std::size_t i = 0; i < 3; ++i) m[i][i] += 1e-9;
    for (std::size_t i = 0; i < 3; ++i)
      for (std::size_t row = 0; row < 3; ++row) {
        if (row == i) continue;
        const double k = m[row][i] / m[i][i];
        for (std::size_t column = i; column < 4; ++column) m[row][column] -= k * m[i][column];
      }
    const Frame next{f.a + m[0][3] / m[0][0], f.b + m[1][3] / m[1][1], f.turn + m[2][3] / m[2][2]};
    // 격자 자리를 떠나지 않는다 (3 cm · 7°)
    if (std::abs(next.a - start.a) > 0.03 || std::abs(next.b - start.b) > 0.03 || std::abs(next.turn - start.turn) > 0.122) break;
    const double moved = std::max({std::abs(next.a - f.a), std::abs(next.b - f.b), std::abs(next.turn - f.turn)});
    f = next;
    if (moved < 1e-4) break;
  }
  return f;
}

}  // namespace open_box_fit_detail

// points: 한 평면의 스캔 점, sensor: 같은 좌표계의 센서 자리, expected: 예상 자리 (지도 등), shape: 상자 안쪽 크기.
//   확실하지 않으면 nullopt — 부른 쪽은 예상 자리를 그대로 쓴다
inline std::optional<OpenBoxFit> fit_open_box(const std::vector<srf_engine::msgs::Point>& points, const srf_engine::msgs::Point& sensor,
                                              const OpenBoxPose& expected, const OpenBoxShape& shape, const OpenBoxFitOptions& o = {}) {
  using namespace open_box_fit_detail;
  if (!(shape.depth > 0.0 && shape.width > 0.0)) return std::nullopt;
  const double hd = shape.depth / 2.0, hw = shape.width / 2.0;
  const double nx = std::cos(expected.facing), ny = std::sin(expected.facing);
  const auto local = [&](const srf_engine::msgs::Point& p) {
    const double dx = p.x - expected.center.x, dy = p.y - expected.center.y;
    return std::array<double, 2>{dx * nx + dy * ny, -dx * ny + dy * nx};
  };
  const auto origin = local(sensor);
  std::vector<Beam> beams;
  for (const auto& point : points)
    if (const auto p = local(point); std::abs(p[0]) <= hd + o.max_shift + o.around && std::abs(p[1]) <= hw + o.max_shift + o.around)
      beams.push_back({p[0], p[1], origin[0], origin[1]});
  if (static_cast<int>(beams.size()) < o.min_points) return std::nullopt;

  constexpr double kDegree = std::numbers::pi / 180.0;
  const int steps = std::max(1, static_cast<int>(std::lround(o.max_shift / kGrid)));  // kGrid 격자로 ± max_shift
  const int turns = static_cast<int>(std::floor(o.max_turn_deg / kTurnStepDeg + 1e-9));
  const auto side = static_cast<std::size_t>(2 * steps + 1);
  struct Best {
    double score = -1e9;
    Frame frame;
  } best;
  std::vector<double> top(side * side, -1e9);  // 자리마다 가장 좋은 점수 (방향 빼고)
  for (int i = -steps; i <= steps; ++i)
    for (int j = -steps; j <= steps; ++j) {
      double& cell = top[static_cast<std::size_t>(i + steps) * side + static_cast<std::size_t>(j + steps)];
      for (int k = -turns; k <= turns; ++k) {
        const Frame f{kGrid * i, kGrid * j, k * kTurnStepDeg * kDegree};
        const double value = score(beams, f, hd, hw, o);
        cell = std::max(cell, value);
        if (value > best.score) best = {value, f};
      }
    }
  for (int i = -steps; i <= steps; ++i)
    for (int j = -steps; j <= steps; ++j)
      if ((std::abs(kGrid * i - best.frame.a) > 2.05 * kGrid || std::abs(kGrid * j - best.frame.b) > 2.05 * kGrid) &&
          std::floor(top[static_cast<std::size_t>(i + steps) * side + static_cast<std::size_t>(j + steps)]) >= std::floor(best.score) - o.ambiguous)
        return std::nullopt;  // 비슷하게 맞는 다른 자리가 있다
  Best fine = best;
  for (int i = -4; i <= 4; ++i)
    for (int j = -4; j <= 4; ++j)
      for (int k = -4; k <= 4; ++k) {
        const Frame f{best.frame.a + 0.005 * i, best.frame.b + 0.005 * j, best.frame.turn + 0.5 * k * kDegree};
        if (const double value = score(beams, f, hd, hw, o); value > fine.score) fine = {value, f};
      }
  const Frame f = refine(beams, fine.frame, hd, hw, o);

  OpenBoxFit fit;
  int through = 0;
  for (const auto& beam : beams) {
    const auto p = f.apply(beam);
    const auto wall = nearest_wall(p, hd, hw);
    if (wall.distance <= o.on_wall) ++(wall.which == 0 ? fit.back : wall.which == 1 ? fit.left : fit.right);
    if (wall.distance > o.near_wall && through_wall(p, hd, hw, o)) ++through;
  }
  if (fit.back < o.min_back || fit.back + fit.left + fit.right < o.min_points || through > 0) return std::nullopt;
  // 옆 자리는 옆벽이 정한다: 양쪽 다 보이거나, 폭을 아니까 한쪽이라도 또렷하면 된다
  if (std::min(fit.left, fit.right) < o.min_side && std::max(fit.left, fit.right) < o.one_side) return std::nullopt;
  if (std::hypot(f.a, f.b) > o.max_shift - 0.01 || std::abs(f.turn) > (o.max_turn_deg - 0.5) * kDegree) return std::nullopt;  // 창 끝 — 실제는 더 멀 수 있다
  fit.pose.center = {expected.center.x + f.a * nx - f.b * ny, expected.center.y + f.a * ny + f.b * nx, expected.center.z};
  fit.pose.facing = expected.facing + f.turn;
  return fit;
}

}  // namespace srf_recycling_ws
