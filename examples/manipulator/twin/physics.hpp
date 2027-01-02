#pragma once
// 팔 하나의 물리값 표: 진짜 역할 (truth) · 맞추기 · 채점이 모두 이 표 하나를 돈다. 파일로는 시뮬레이터의 물성 파일이다 (simulator --physics 로 그대로 넣는다)
//   typical = 데이터시트 · configs/simulator/robots/arm.yaml 의 보통 값, spread = 팔마다 그만큼 다를 수 있는 폭 (1σ), why = 폭의 근거
#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "srf_simulator/config/physics_config.hpp"
#include "srf_twin/calibration/fit.hpp"
#include "srf_twin/track.hpp"

namespace manipulator::twin {

using srf_twin::kDeg;

enum P : std::size_t {
  kGain1, kGain2, kGain3, kGain4, kFriction1, kFriction2, kFriction3, kFriction4, kDamping1, kDamping2, kDamping3, kDamping4,
  kArmMass, kGripperMass, kZero1, kZero2, kZero3, kZero4, kCurrentRatio, kCommandDelay, kStatusDelay, kPhysicsCount
};

inline constexpr std::array<srf_twin::Parameter, kPhysicsCount> kPhysics{{
    {"joint1_gain", "N·m/rad", 30.0, 4.0, "XM430 위치 P 게인을 관절 강성으로 본 값. 전압 11.1 – 12.6 V 만큼 달라진다"},
    {"joint2_gain", "N·m/rad", 30.0, 4.0, "같다"},
    {"joint3_gain", "N·m/rad", 30.0, 4.0, "같다"},
    {"joint4_gain", "N·m/rad", 30.0, 4.0, "같다"},
    {"joint1_friction", "N·m", 0.10, 0.04, "XM430-W350 (353:1) 의 정지 마찰, 정지 토크 4.1 N·m 의 2 – 4 %"},
    {"joint2_friction", "N·m", 0.10, 0.04, "같다"},
    {"joint3_friction", "N·m", 0.10, 0.04, "같다"},
    {"joint4_friction", "N·m", 0.10, 0.04, "같다"},
    {"joint1_damping", "N·m·s/rad", 0.05, 0.02, "감속기 점성 (잰 값이 아니다)"},
    {"joint2_damping", "N·m·s/rad", 0.05, 0.02, "같다"},
    {"joint3_damping", "N·m·s/rad", 0.05, 0.02, "같다"},
    {"joint4_damping", "N·m·s/rad", 0.05, 0.02, "같다"},
    {"arm_mass", "배", 1.0, 0.08, "link3 · link4 (URDF 대비): 나사 · 배선"},
    {"gripper_mass", "배", 1.0, 0.10, "link5 · 손가락 · 손목 카메라와 받침 (URDF 대비): 케이블 · 나사"},
    {"joint1_zero", "rad", 0.0, 0.5 * kDeg, "혼 조립 · 원점 잡기 오차 (잰 각 − 참 각)"},
    {"joint2_zero", "rad", 0.0, 0.5 * kDeg, "같다"},
    {"joint3_zero", "rad", 0.0, 0.5 * kDeg, "같다"},
    {"joint4_zero", "rad", 0.0, 0.5 * kDeg, "같다"},
    {"current_ratio", "배", 1.0, 0.10, "전류 → 힘 눈금 (토크 상수의 낱개 차)"},
    {"command_delay", "s", 0.03, 0.01, "명령이 모터에 닿기까지 (시리얼 115200 · OpenCR 루프)"},
    {"status_delay", "s", 0.015, 0.005, "잰 값이 PC 에 닿기까지 (같은 길)"},
}};
using Values = std::vector<double>;  // 표의 차례
[[nodiscard]] Values typical();

// 물성 파일의 칸: robots.arm (그 안의 objects.<link> 와 current_ratio · command_delay · status_delay)
[[nodiscard]] srf_simulator::PhysicsConfig to_config(const Values& values, const std::string& urdf);
[[nodiscard]] Values from_config(const srf_simulator::PhysicsConfig& config, const std::string& urdf);  // 안 적힌 칸은 보통 값

}  // namespace manipulator::twin
