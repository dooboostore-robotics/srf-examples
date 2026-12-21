// 트인 상자 자리를 스캔으로 재기 (open_box_fit.hpp): 빛을 쏘아 만든 방 + 실물 로봇이 상자 (회수통) 앞에서 받은 스캔 3 개 (2026-12-10)
#include "nodes/mission/open_box_fit.hpp"
#include "test_framework.hpp"

#include <array>
#include <cmath>
#include <numbers>
#include <random>
#include <vector>

namespace {

using srf_engine::msgs::Point;
using srf_recycling_ws::OpenBoxPose;
using srf_recycling_ws::fit_open_box;

constexpr double kDegree = std::numbers::pi / 180.0;
constexpr double kHalfDepth = 0.095, kHalfWidth = 0.12;  // 시험 상자 (0.19 x 0.24 m)
const srf_recycling_ws::OpenBoxShape kShape{0.19, 0.24};

struct Segment {
  Point a, b;
};

Point in_bin(const OpenBoxPose& bin, double s, double t) {  // s = 입구 쪽 +, t = 왼쪽 +
  const double c = std::cos(bin.facing), n = std::sin(bin.facing);
  return {bin.center.x + c * s - n * t, bin.center.y + n * s + c * t, 0.0};
}

std::vector<Segment> bin_walls(const OpenBoxPose& bin) {
  const auto corner = [&](double s, double t) { return in_bin(bin, s * kHalfDepth, t * kHalfWidth); };
  return {{corner(-1, -1), corner(-1, 1)}, {corner(-1, 1), corner(1, 1)}, {corner(-1, -1), corner(1, -1)}};
}

Segment room_wall(const OpenBoxPose& bin, double behind) {  // 통 뒤 behind (m) 의 긴 벽
  return {in_bin(bin, -kHalfDepth - behind, -2.0), in_bin(bin, -kHalfDepth - behind, 2.0)};
}

std::vector<Point> scan(const Point& lidar, const std::vector<Segment>& walls) {  // 1° 마다, 거리 잡음 4 mm
  std::mt19937 random(7);
  std::normal_distribution<double> noise(0.0, 0.004);
  std::vector<Point> points;
  for (int degree = 0; degree < 360; ++degree) {
    const double dx = std::cos(degree * kDegree), dy = std::sin(degree * kDegree);
    double best = 1e9;
    for (const auto& w : walls) {
      const double ex = w.b.x - w.a.x, ey = w.b.y - w.a.y, d = dx * ey - dy * ex;
      if (std::abs(d) < 1e-12) continue;
      const double ax = w.a.x - lidar.x, ay = w.a.y - lidar.y;
      const double r = (ax * ey - ay * ex) / d, u = (ax * dy - ay * dx) / d;
      if (r > 0.0 && u >= 0.0 && u <= 1.0) best = std::min(best, r);
    }
    if (best < 8.0) points.push_back({lidar.x + (best + noise(random)) * dx, lidar.y + (best + noise(random)) * dy, 0.0});
  }
  return points;
}

double distance(const Point& a, const Point& b) { return std::hypot(a.x - b.x, a.y - b.y); }

const OpenBoxPose kBin{{2.2, 1.0, 0.0}, std::numbers::pi};      // 지도의 pet 회수통 (서쪽이 입구)
const Point kLidar = in_bin(kBin, kHalfDepth + 0.234, 0.0);  // 앞면 17 cm 앞에 선 로봇의 라이다

struct RealScan {
  Point lidar;
  OpenBoxPose camera_saw;  // 카메라로 본 통 자리 (예상 자리로 쓴다)
  std::vector<std::array<double, 2>> points;
};

const RealScan kAgainstWall{{-0.0356, -0.5456, 0.0}, {{0.011, -1.176, 0.0}, 1.6138}, {
    {0.034, -1.114}, {0.09, -1.355}, {0.102, -1.357}, {0.115, -1.356}, {0.128, -1.358}, {0.141, -1.358},
    {0.153, -1.357}, {0.166, -1.356}, {0.179, -1.357}, {0.193, -1.359}, {0.206, -1.359}, {0.22, -1.36},
    {0.233, -1.36}, {0.247, -1.36}, {0.262, -1.362}, {0.275, -1.361}, {0.29, -1.361}, {0.304, -1.362},
    {0.319, -1.363}, {0.336, -1.366}, {0.351, -1.365}, {0.366, -1.365}, {0.382, -1.366}, {0.398, -1.366},
    {0.415, -1.368}, {0.432, -1.369}, {0.45, -1.371}, {-0.42, -1.344}, {-0.405, -1.344}, {-0.391, -1.346},
    {-0.377, -1.345}, {-0.362, -1.345}, {-0.348, -1.345}, {-0.334, -1.345}, {-0.321, -1.346}, {-0.202, -1.078},
    {-0.202, -1.106}, {-0.203, -1.138}, {-0.205, -1.179}, {-0.215, -1.25}, {-0.211, -1.279}, {-0.2, -1.281},
    {-0.188, -1.281}, {-0.177, -1.283}, {-0.166, -1.283}, {-0.155, -1.284}
}};

const RealScan kAgainstLongWall{{0.6326, 0.0333, 0.0}, {{1.252, -0.057, 0.0}, 3.0444}, {
    {1.433, 0.012}, {1.429, 0.024}, {1.431, 0.036}, {1.433, 0.048}, {1.437, 0.06}, {1.439, 0.072}, {1.443, 0.084},
    {1.447, 0.097}, {1.445, 0.109}, {1.448, 0.121}, {1.449, 0.134}, {1.452, 0.147}, {1.455, 0.16}, {1.456, 0.172},
    {1.456, 0.185}, {1.459, 0.198}, {1.463, 0.212}, {1.466, 0.226}, {1.468, 0.24}, {1.471, 0.254}, {1.475, 0.269},
    {1.476, 0.283}, {1.478, 0.298}, {1.481, 0.313}, {1.487, 0.329}, {1.487, 0.344}, {1.49, 0.36}, {1.341, -0.495},
    {1.343, -0.481}, {1.346, -0.467}, {1.349, -0.452}, {1.35, -0.437}, {1.353, -0.424}, {1.111, -0.243},
    {1.134, -0.247}, {1.16, -0.253}, {1.189, -0.259}, {1.22, -0.265}, {1.266, -0.277}, {1.303, -0.284},
    {1.306, -0.273}, {1.307, -0.262}, {1.309, -0.251}, {1.312, -0.24}, {1.312, -0.229}, {1.288, -0.208},
    {1.313, -0.243}, {1.36, -0.25}, {1.356, -0.236}, {1.353, -0.222}, {1.355, -0.211}, {1.356, -0.199},
    {1.366, -0.19}, {1.37, -0.18}, {1.369, -0.167}, {1.36, -0.153}, {1.369, -0.144}, {1.355, -0.129},
    {1.353, -0.117}, {1.358, -0.107}, {1.357, -0.096}, {1.361, -0.085}, {1.375, -0.076}, {1.387, -0.067},
    {1.386, -0.055}, {1.408, -0.046}, {1.422, -0.012}, {1.425, -0}, {1.428, 0.012}, {1.429, 0.024}, {1.432, 0.036},
    {1.435, 0.048}, {1.437, 0.06}, {1.437, 0.072}, {1.438, 0.084}, {1.443, 0.096}, {1.444, 0.109}, {1.445, 0.121},
    {1.448, 0.134}, {1.45, 0.147}, {1.453, 0.16}, {1.456, 0.173}, {1.459, 0.186}, {1.462, 0.2}, {1.462, 0.213},
    {1.467, 0.227}, {1.467, 0.241}, {1.47, 0.255}, {1.472, 0.269}, {1.476, 0.284}, {1.478, 0.299}, {1.48, 0.313},
    {1.485, 0.33}, {1.487, 0.345}, {1.49, 0.361}
}};

const RealScan kOverTheTop{{0.7318, -0.0572, 0.0}, {{1.351, -0.222, 0.0}, 2.9136}, {
    {1.531, -0.234}, {1.522, -0.22}, {1.527, -0.208}, {1.529, -0.196}, {1.533, -0.185}, {1.533, -0.172},
    {1.537, -0.161}, {1.54, -0.149}, {1.544, -0.137}, {1.547, -0.125}, {1.549, -0.113}, {1.553, -0.101},
    {1.555, -0.089}, {1.559, -0.076}, {1.562, -0.064}, {1.563, -0.051}, {1.568, -0.039}, {1.571, -0.026},
    {1.574, -0.013}, {1.58, -0}, {1.583, 0.013}, {1.585, 0.026}, {1.59, 0.04}, {1.594, 0.053}, {1.598, 0.067},
    {1.599, 0.081}, {1.603, 0.095}, {1.607, 0.11}, {1.61, 0.124}, {1.615, 0.139}, {1.617, 0.154}, {1.41, -0.682},
    {1.415, -0.667}, {1.195, -0.438}, {1.217, -0.445}, {1.431, -0.591}, {1.436, -0.579}, {1.437, -0.563},
    {1.438, -0.548}, {1.438, -0.532}, {1.437, -0.516}, {1.441, -0.504}, {1.442, -0.489}, {1.445, -0.477},
    {1.449, -0.464}, {1.452, -0.452}, {1.451, -0.438}, {1.466, -0.485}, {1.455, -0.464}, {1.457, -0.451},
    {1.46, -0.438}, {1.462, -0.426}, {1.466, -0.414}, {1.468, -0.402}, {1.471, -0.389}, {1.47, -0.376},
    {1.472, -0.364}, {1.479, -0.353}, {1.48, -0.341}, {1.483, -0.329}, {1.484, -0.317}, {1.484, -0.305},
    {1.479, -0.291}, {1.482, -0.28}, {1.502, -0.273}, {1.515, -0.264}, {1.518, -0.252}, {1.52, -0.24},
    {1.522, -0.229}, {1.525, -0.217}, {1.528, -0.205}, {1.531, -0.193}, {1.534, -0.182}, {1.537, -0.17},
    {1.54, -0.158}, {1.544, -0.146}, {1.546, -0.134}, {1.55, -0.122}, {1.552, -0.11}, {1.553, -0.098},
    {1.557, -0.086}, {1.558, -0.073}, {1.563, -0.061}, {1.567, -0.048}, {1.57, -0.036}, {1.574, -0.023},
    {1.577, -0.01}, {1.581, 0.003}, {1.584, 0.016}, {1.586, 0.029}, {1.591, 0.043}, {1.592, 0.056}, {1.596, 0.07},
    {1.598, 0.084}, {1.601, 0.098}, {1.606, 0.112}, {1.609, 0.127}, {1.616, 0.142}, {1.617, 0.157}
}};

std::optional<srf_recycling_ws::OpenBoxFit> fit_real(const RealScan& real) {
  std::vector<Point> points;
  for (const auto& p : real.points) points.push_back({p[0], p[1], 0.0});
  return fit_open_box(points, real.lidar, real.camera_saw, kShape);
}

}  // namespace

SRF_TEST(open_box_fit_corrects_a_wrong_expected_pose) {
  const auto walls = bin_walls(kBin);
  const std::vector<std::array<double, 3>> errors{{0.0, 0.0, 0.0}, {0.08, -0.06, 6.0}, {-0.10, 0.05, -8.0}, {0.03, 0.12, 4.0}};  // m, m, 도
  for (const auto& [x, y, degrees] : errors) {
    const OpenBoxPose expected{{kBin.center.x + x, kBin.center.y + y, 0.0}, kBin.facing + degrees * kDegree};
    const auto fit = fit_open_box(scan(kLidar, walls), kLidar, expected, kShape);
    CHECK(fit.has_value());
    if (!fit) continue;
    CHECK(distance(fit->pose.center, kBin.center) < 0.01);
    CHECK(std::abs(std::remainder(fit->pose.facing - kBin.facing, 2 * std::numbers::pi)) < 2.0 * kDegree);
  }
}

SRF_TEST(open_box_fit_is_not_fooled_by_a_long_wall_behind_the_bin) {
  for (const double behind : {0.004, 0.02, 0.08}) {
    auto walls = bin_walls(kBin);
    walls.push_back(room_wall(kBin, behind));
    const auto fit = fit_open_box(scan(kLidar, walls), kLidar, {{kBin.center.x + 0.06, kBin.center.y + 0.05, 0.0}, kBin.facing}, kShape);
    CHECK(fit.has_value() && distance(fit->pose.center, kBin.center) < 0.015);
  }
}

SRF_TEST(open_box_fit_gives_up_when_the_bin_is_not_really_seen) {
  CHECK(!fit_open_box({}, kLidar, kBin, kShape).has_value());
  CHECK(!fit_open_box(scan(kLidar, {room_wall(kBin, 0.0)}), kLidar, kBin, kShape).has_value());  // 벽만
  CHECK(!fit_open_box(scan(kLidar, {bin_walls(kBin)[0]}), kLidar, kBin, kShape).has_value());  // 뒷벽만 — 옆 자리를 모른다
  CHECK(!fit_open_box(scan(kLidar, bin_walls(kBin)), kLidar, kBin, {}).has_value());  // 크기를 안 줬다
  const OpenBoxPose far{{kBin.center.x + 0.17, kBin.center.y + 0.17, 0.0}, kBin.facing};  // 24 cm 어긋남 — 창 밖
  const auto fit = fit_open_box(scan(kLidar, bin_walls(kBin)), kLidar, far, kShape);
  CHECK(!fit || distance(fit->pose.center, kBin.center) < 0.015);  // 틀린 자리를 맞았다고 하지 않는다
}

SRF_TEST(open_box_fit_on_real_scans) {
  // 상자가 방 벽에 붙어 있다. 실제 자리를 자로 잰 것은 아니다 — 먼저 쓰던 파이썬 구현과 같은 답인지 본다
  const auto a = fit_real(kAgainstWall), b = fit_real(kAgainstLongWall);
  CHECK(a.has_value() && distance(a->pose.center, {-0.089, -1.193, 0.0}) < 0.003);
  CHECK(b.has_value() && distance(b->pose.center, {1.268, -0.149, 0.0}) < 0.003);
  CHECK(!fit_real(kOverTheTop).has_value());  // 스캔 평면이 상자 위로 지나가 방 벽만 봤다
}

SRF_TEST(open_box_fit_size_and_search_window_come_from_the_caller) {
  // 다른 크기의 상자 (0.40 x 0.60 m) 를 크게 어긋난 예상 자리 (0.30 m · 20°) 에서: 기본 창 (0.20 m) 으로는 모르고, 창을 넓히면 맞춘다
  const OpenBoxPose big{{2.0, 0.5, 0.0}, std::numbers::pi};
  const auto corner = [&](double s, double t) { return in_bin(big, s * 0.20, t * 0.30); };
  const std::vector<Segment> walls{{corner(-1, -1), corner(-1, 1)}, {corner(-1, 1), corner(1, 1)}, {corner(-1, -1), corner(1, -1)}};
  const Point sensor = in_bin(big, 0.20 + 0.45, 0.0);
  const OpenBoxPose expected{{big.center.x + 0.24, big.center.y - 0.18, 0.0}, big.facing + 20.0 * kDegree};
  const auto points = scan(sensor, walls);
  const auto narrow = fit_open_box(points, sensor, expected, {0.40, 0.60});
  CHECK(!narrow || distance(narrow->pose.center, big.center) < 0.015);  // 창 밖 — 틀린 자리를 맞았다고 하지 않는다
  srf_recycling_ws::OpenBoxFitOptions wide;
  wide.max_shift = 0.40;
  wide.max_turn_deg = 30.0;
  const auto fit = fit_open_box(points, sensor, expected, {0.40, 0.60}, wide);
  CHECK(fit.has_value() && distance(fit->pose.center, big.center) < 0.01);
  CHECK(fit.has_value() && std::abs(std::remainder(fit->pose.facing - big.facing, 2 * std::numbers::pi)) < 2.0 * kDegree);
}
