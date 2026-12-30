#pragma once

// 시뮬레이터의 3D 라이다: 31 줄 (위아래 ±45°, 3° 마다 — 드론에 흔한 넓은 화각) × 360° (1° 마다), 0.1 ~ 5 m. 프레임은 URDF 의 lidar_link (x 앞 · y 왼쪽 · z 위), 색 없음.
//   월드의 물리 (MuJoCo 형상) 로 광선을 쏜다 — 장면 사본 (RaySnapshot) 에 쏘니 시뮬레이션 걸음과 겹치지 않는다. 로봇 자신은 안 보인다 (로봇 group 은 뺀다).
//   3D 라이다는 드라이버 라이브러리 (opencr-srf · lds03-srf 같은) 가 아직 없어 장치 어댑터가 아니라 클라우드를 바로 만든다 (main 이 lidar/points 로 낸다).
//   잡음 (noisy): 거리 σ 1 cm (16 줄 라이다의 흔한 값 — 실기를 잰 값이 아니다)
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_simulator/physics.hpp"

class SimulatorLidar3d {
 public:
  static constexpr double kRangeSigma = 0.01;
  static constexpr double kMinElevationDeg = -45.0, kMaxElevationDeg = 45.0, kRingStepDeg = 3.0, kRange = 5.0;  // pcr 의 clear_miss_* 와 같아야 한다
  static constexpr const char* kFrame = "lidar_link";
  // 라이다의 월드 자세: 자리 · yaw
  struct Mount {
    double x = 0.0, y = 0.0, z = 0.0, yaw = 0.0;
  };

  explicit SimulatorLidar3d(bool noisy = true, std::uint32_t seed = 42) : noisy_(noisy), rng_(seed) {}

  // world: 광선이 보는 장면 (사본). 환경 (바닥 · 벽 · 물체 · 낮은 턱) 은 본다, 로봇 몸은 안 본다
  srf_engine::msgs::PointCloud2 scan(const srf_simulator::RaySnapshot& world, const Mount& sensor, double stamp) {
    const std::array<double, 3> o3{sensor.x, sensor.y, sensor.z};
    constexpr std::array<unsigned char, 6> kGroups{1, 0, 1, 0, 0, 0};  // 환경 (0) · 낮은 턱 (2) — 로봇 몸 (1) 은 뺀다
    const double rad = srf_engine::math::kPi / 180.0;
    const double c = std::cos(sensor.yaw), s = std::sin(sensor.yaw);
    std::normal_distribution<double> normal(0.0, kRangeSigma);
    std::vector<std::array<float, 3>> points;
    for (int ring = 0; kMinElevationDeg + kRingStepDeg * ring <= kMaxElevationDeg + 1e-9; ++ring) {
      const double elevation = (kMinElevationDeg + kRingStepDeg * ring) * rad, ce = std::cos(elevation), se = std::sin(elevation);
      for (int i = 0; i < 360; ++i) {
        const double local[3] = {ce * std::cos(i * rad), ce * std::sin(i * rad), se};
        const std::array<double, 3> d{c * local[0] - s * local[1], s * local[0] + c * local[1], local[2]};
        const double hit = world.ray(o3, d, kGroups);
        if (hit > kRange || hit < 0.1) continue;
        const double range = noisy_ ? hit + normal(rng_) : hit;
        points.push_back({static_cast<float>(local[0] * range), static_cast<float>(local[1] * range), static_cast<float>(local[2] * range)});
      }
    }
    return srf_engine::make_cloud(points, {}, kFrame, stamp);
  }

  [[nodiscard]] std::string noise_summary() const {
    if (!noisy_) return "off";
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "range sigma=%.3f m", kRangeSigma);
    return buffer;
  }

 private:
  bool noisy_;
  std::mt19937 rng_;
};
