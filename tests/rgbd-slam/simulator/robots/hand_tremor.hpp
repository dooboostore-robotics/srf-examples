#pragma once

// 손에 든 몸의 흔들림: 위치 · 각 여섯 축이 저마다 1 Hz 아래로 거른 잡음을 따르고, 빨리 돌수록 · 걸을수록 커진다. 같은 seed 면 같다.
//   값은 실물 녹화 (2026-12-22, 특징점 · ICP 로 잰 카메라 자세): 돌기 130220 · 135342 (121005 로 확인), 서 있기 · 걷기 181941 · 182236 (0.6–0.7 m/s). 150826 (0.8 m/s) 은 걸을 때 이보다 1.3–1.8 배 흔들렸다.
#include <array>
#include <cmath>
#include <cstdint>
#include <random>

struct HandTremor {
  static constexpr double kPosition = 0.004, kSidePerTurn = 0.030, kHeightPerTurn = 0.014, kHeightPerSpeed = 0.006;  // σ m, m/(rad/s), m/(m/s): 가만히 4 mm · 67°/s 로 돌 때 수평 4 cm · 높이 2 cm
  static constexpr double kAngle = 0.007, kAnglePerTurn = 0.033;  // σ rad, rad/(rad/s): 가만히 0.4° · 67°/s 로 돌 때 2.6° (걷는 빠르기는 거의 더하지 않는다)
  static constexpr double kTime = 0.16;  // s: 1 차 거르개 둘을 잇는다 (꺾이는 곳 1 Hz — 세기의 90 % 가 1.5 Hz 아래)

  explicit HandTremor(std::uint32_t seed) : rng(seed) {}

  // turn: 몸이 도는 빠르기 (rad/s), speed: 걷는 빠르기 (m/s)
  void step(double turn, double speed, double dt) {
    const double follow = 1.0 - std::exp(-dt / kTime), unit = 2.0 / std::sqrt(follow);  // unit: 나온 값의 σ 가 1 이 되는 입력
    const double side = kPosition + kSidePerTurn * std::abs(turn), height = kPosition + kHeightPerTurn * std::abs(turn) + kHeightPerSpeed * speed;
    const double angle = kAngle + kAnglePerTurn * std::abs(turn);
    const std::array<double, 6> sigma{side, side, height, angle, angle, angle};
    for (std::size_t i = 0; i < offset.size(); ++i) {
      first[i] += (normal(rng) * unit - first[i]) * follow;
      second[i] += (first[i] - second[i]) * follow;
      offset[i] = second[i] * sigma[i];
    }
  }

  std::array<double, 6> offset{};  // x · y · z (m) · roll · pitch · yaw (rad)

 private:
  std::mt19937 rng;
  std::normal_distribution<double> normal;
  std::array<double, 6> first{}, second{};
};
