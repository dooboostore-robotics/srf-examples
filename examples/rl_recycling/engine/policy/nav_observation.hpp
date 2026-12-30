#pragma once

#include <array>
#include <vector>

#include "srf_nav/controllers/controller.hpp"

namespace rl_recycling {

// 주행 정책이 보는 센서 원본값. pose · path 는 같은 틀 (map 이든 odom 이든)
struct NavSensors {
  srf_nav::Pose2 pose;
  std::vector<srf_nav::Pose2> path;       // 끝점의 yaw = 도착 방향
  std::vector<float> ranges;              // base_scan 의 360 줄 (0 = 앞, 반시계, 1 도씩). 빈 줄은 inf
  srf_nav::Velocity velocity;             // odom
  double gyro = 0.0;                      // imu 의 z
  std::array<float, 4> previous_action{};  // 바로 앞 정책 출력 (v, w), 그 앞 (v, w)
  bool holding = false;
};

// 센서 원본값 → 관측 59 (nav_spec() 의 차례). 정의는 examples/rl_recycling/ml/rl_nav/env.py 맨 위, 맞는지는 정책 폴더의 samples.json 으로 시험한다
std::vector<float> nav_observation(const NavSensors& sensors);

}  // namespace rl_recycling
