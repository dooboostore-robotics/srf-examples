#pragma once
// Universal Robots 6축 팔 (shoulder_pan · shoulder_lift · elbow · wrist_1 · wrist_2 · wrist_3) — 팔만 (끝의 도구 플랜지까지). 그리퍼 · 카메라 같은 도구는 단 쪽이 플랜지에 붙인다.
//   링크 구조는 실제 로봇을 1:1 로 따른다 — UR5e: MuJoCo Menagerie universal_robots_ur5e/ur5e.xml 의 몸 위치 · 회전 · 관절 축 · 관성 · 충돌 형상 (수치만, 메시는 안 씀).
//   UR3e: Universal Robots 공식 DH 값 (d1 · a2 · a3 · d4 · d5 · d6) 과 링크 질량. 어깨 · 팔꿈치 옆 오프셋 (d4 를 세 조각으로 나눈 것) 과 형상 반지름은 UR5e 비율로 어림했다.
//   몸은 코드가 진실 (RobotBuilder 로 MuJoCo 에 쌓는다).
#include <string>
#include <vector>

#include "srf_simulator/robots/robot_builder.hpp"

namespace scenario {

using srf_simulator::robots::Motor;
using srf_simulator::robots::Quat;
using srf_simulator::robots::RobotBuilder;
using srf_simulator::robots::Vec3;

struct UrArmSpec {
  const char* model;
  // 링크 (m): 어깨 높이 · 어깨 옆 · 위팔 · 팔꿈치 옆 (−) · 아래팔 · 손목1 옆 · 손목2 길이 · 플랜지까지
  double d1, shoulder_y, a2, forearm_y, a3, wrist1_y, d5, d6;
  // 질량 (kg): 받침 · 어깨 · 위팔 · 아래팔 · 손목1 · 손목2 · 손목3
  double m_base, m_shoulder, m_upper, m_fore, m_wrist1, m_wrist2, m_wrist3;
  // 형상 반지름 (m): 어깨 하우징 · 위팔 관 · 팔꿈치 하우징 · 아래팔 관 · 손목
  double r_shoulder, r_upper, r_elbow, r_fore, r_wrist;
  Motor big_joint, wrist_joint;  // 어깨 · 팔꿈치 / 손목 셋
  double armature;

  [[nodiscard]] double scale() const { return r_shoulder / 0.06; }  // 형상 크기 비 (UR5e = 1)

  static UrArmSpec ur5e();  // 도달 0.85 m
  static UrArmSpec ur3e();  // 도달 0.5 m
};

// 만든 팔: 관절 6 (어깨 → 손목 순, prefix 붙은 이름) · 도구 플랜지 몸 (플랜지 면, z = 밖으로 — 도구를 여기에 단다)
struct UrArm {
  std::vector<std::string> joints;
  mjsBody* flange = nullptr;
};

// mount 몸에 pos · quat 자리로 받침을 놓고 팔을 쌓는다. 이름은 모두 prefix 로 시작 (예: "arm_shoulder_pan"), 플랜지 몸 = prefix + "tool"
UrArm build_ur_arm(RobotBuilder& builder, mjsBody* mount, const std::string& prefix, const UrArmSpec& spec, Vec3 pos, Quat quat = {1, 0, 0, 0});

// 관절 이름 (prefix 없이) 의 한계 (rad): UR 은 ±2π, 팔꿈치만 ±π
void ur_joint_range(const std::string& joint, double& lower, double& upper);

}  // namespace scenario
