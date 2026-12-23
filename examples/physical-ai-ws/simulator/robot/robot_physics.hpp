#pragma once
// 로봇 하나의 물리값 표: 진짜 역할 (truth) · 복제 (twin) · 맞추기 · 채점이 모두 이 표 하나를 돈다.
//   typical = 데이터시트 · URDF 로 아는 보통 값, spread = 로봇마다 그만큼 다를 수 있는 폭 (1σ), why = 폭의 근거
#include <array>
#include <cstddef>
#include <string>

namespace physical_ai::sim {

struct PhysicsValue {
  const char* name;
  const char* unit;
  double typical, spread;
  const char* why;
};

inline constexpr double kDeg = 3.14159265358979323846 / 180.0;

enum P : std::size_t {
  kWheelLeftRatio, kWheelRightRatio, kWheelLeftRadius, kWheelRightRadius, kWheelGap, kWheelDamping, kFloorFriction, kBaseMass,
  kGain1, kGain2, kGain3, kGain4, kFriction1, kFriction2, kFriction3, kFriction4, kDamping1, kDamping2, kDamping3, kDamping4,
  kArmTorqueLimit, kGripForce, kArmMass, kGripperMass, kZero1, kZero2, kZero3, kZero4, kCurrentRatio, kCommandDelay, kStatusDelay,
  kPhysicsCount
};

inline constexpr std::array<PhysicsValue, kPhysicsCount> kPhysics{{
    {"wheel_left_ratio", "배", 1.0, 0.02, "명령한 바퀴 속도 대비 실제 (XM430 속도 눈금 0.229 rpm = 0.2 m/s 에서 0.4 %, 짐이 걸리면 더 처진다)"},
    {"wheel_right_ratio", "배", 1.0, 0.02, "같다"},
    {"wheel_left_radius", "m", 0.033, 0.0005, "고무 바퀴 닳음 · 눌림 (지름 66 mm 에 ±1 mm)"},
    {"wheel_right_radius", "m", 0.033, 0.0005, "같다"},
    {"wheel_separation", "m", 0.288, 0.004, "폭 18 mm 바퀴의 닿는 자리. 순정 0.287, URDF 0.288"},
    {"wheel_damping", "N·m·s/rad", 0.05, 0.02, "감속기의 뻑뻑함 (잰 값이 아니다)"},
    {"floor_friction", "-", 0.8, 0.15, "고무 ↔ 마루 · 장판 0.5 – 1.1"},
    {"base_mass", "배", 1.0, 0.1, "배터리 · 배선 · 보드 (URDF 대비)"},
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
    {"arm_torque_limit", "N·m", 4.1, 0.4, "XM430-W350 정지 토크 4.1 N·m (12 V), 전압 · 온도 ±10 %"},
    {"grip_force", "N", 10.0, 2.0, "그리퍼 전류 한도에서 어림한 힘"},
    {"arm_mass", "배", 1.0, 0.08, "link2 – link4 (URDF 대비): 나사 · 배선"},
    {"gripper_mass", "배", 1.0, 0.10, "link5 · 손가락 · 손목 카메라와 받침 (URDF 대비): 케이블 · 나사"},
    {"joint1_zero", "rad", 0.0, 0.5 * kDeg, "혼 조립 · 원점 잡기 오차 (잰 각 − 참 각)"},
    {"joint2_zero", "rad", 0.0, 0.5 * kDeg, "같다"},
    {"joint3_zero", "rad", 0.0, 0.5 * kDeg, "같다"},
    {"joint4_zero", "rad", 0.0, 0.5 * kDeg, "같다"},
    {"current_ratio", "배", 1.0, 0.10, "전류 → 힘 눈금 (토크 상수의 낱개 차)"},
    {"command_delay", "s", 0.03, 0.01, "명령이 모터에 닿기까지 (시리얼 115200 · OpenCR 루프)"},
    {"status_delay", "s", 0.015, 0.005, "잰 값이 PC 에 닿기까지 (같은 길)"},
}};

struct RobotPhysics {
  std::array<double, kPhysicsCount> value;
  RobotPhysics() {
    for (std::size_t i = 0; i < kPhysicsCount; ++i) value[i] = kPhysics[i].typical;
  }
  [[nodiscard]] double operator[](std::size_t i) const { return value[i]; }
  double& operator[](std::size_t i) { return value[i]; }
  double operator[](double) const = delete;  // 이름이 같은 로봇 상수 (double) 로 잘못 찾지 않게

  static RobotPhysics load(const std::string& path);  // "이름: 값" 의 yaml. 모르는 이름이면 std::runtime_error, 없는 이름은 보통 값
  void save(const std::string& path, const std::string& header) const;
};

// 모델 (RobotPhysics) 에 없는 효과 — truth 에만 넣어, 맞추기가 모르는 것이 있을 때를 본다
struct Unmodeled {
  double backlash = 0.0;       // rad, 관절마다 (XM430 15 arcmin = 0.25°)
  double heat_fade = 0.0;      // 데워지며 게인이 줄어드는 몫 (0.1 = 10 %)
  double heat_seconds = 60.0;  // 시정수
};

}  // namespace physical_ai::sim
