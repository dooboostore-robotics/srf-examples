#include "robot/mobile_manipulator/ur_arm.hpp"

#include <algorithm>
#include <cmath>

namespace scenario {

using namespace srf_simulator::robots;

namespace {

constexpr double kPi = 3.14159265358979323846;
const Quat kAlongY{1, 1, 0, 0};       // 형상 축 z → y (관절 하우징이 관절 축을 따라 눕는다)
const Quat kTurnY{1, 0, 1, 0};        // 몸 회전: y 둘레 90° (Menagerie 의 quat="1 0 1 0")
const Quat kTool{-1, 1, 0, 0};        // 플랜지 자리 (Menagerie attachment_site): 도구 z = 손목3 의 y

// 실제 UR 겉모습: 링크 관은 밝은 은회색 (금속), 관절 하우징은 짙은 회색, 하우징 가운데 파란 띠
const Look kLink{{0.86, 0.87, 0.89}, "brushed_metal", 0.25, 0.55};
const Look kJoint{{0.30, 0.30, 0.31}, "plastic", 0.2, 0.35};
const Look kBlue{{0.49, 0.678, 0.80}, "plastic", 0.2, 0.5};

// 막대 관성 (질량 m, 길이 L, 반지름 r, 축 z)
Vec3 rod(double m, double length, double r) {
  const double side = m * (3.0 * r * r + length * length) / 12.0;
  return {side, side, m * r * r / 2.0};
}

// 관절 하우징 (캡슐, 관절 축 방향) + 가운데 파란 띠 (장식)
void housing(RobotBuilder& b, mjsBody* body, const std::string& name, double r, double half, Vec3 pos, Quat quat) {
  b.geom(body, name, mjGEOM_CAPSULE, {r, half, 0}, pos, quat, -1.0, kJoint);
  b.geom(body, name + "_band", mjGEOM_CYLINDER, {r * 1.03, std::min(0.012, half * 0.3), 0}, pos, quat, -1.0, kBlue, false);
}

}  // namespace

UrArmSpec UrArmSpec::ur5e() {
  UrArmSpec s{};
  s.model = "UR5e";
  s.d1 = 0.163, s.shoulder_y = 0.138, s.a2 = 0.425, s.forearm_y = -0.131, s.a3 = 0.392, s.wrist1_y = 0.127, s.d5 = 0.1, s.d6 = 0.1;
  s.m_base = 4.0, s.m_shoulder = 3.7, s.m_upper = 8.393, s.m_fore = 2.275, s.m_wrist1 = 1.219, s.m_wrist2 = 1.219, s.m_wrist3 = 0.1889;
  s.r_shoulder = 0.06, s.r_upper = 0.05, s.r_elbow = 0.055, s.r_fore = 0.038, s.r_wrist = 0.04;
  s.big_joint = {2000, 400, 150}, s.wrist_joint = {500, 100, 28}, s.armature = 0.1;  // Menagerie size3 · size1
  return s;
}

UrArmSpec UrArmSpec::ur3e() {
  UrArmSpec s{};
  s.model = "UR3e";
  s.d1 = 0.15185, s.a2 = 0.24355, s.a3 = 0.2132, s.d5 = 0.08535, s.d6 = 0.0921;
  s.shoulder_y = 0.12, s.forearm_y = -0.093, s.wrist1_y = 0.104;  // 합 = d4 0.13105 (나눈 비율은 어림)
  s.m_base = 1.0, s.m_shoulder = 1.98, s.m_upper = 3.4445, s.m_fore = 1.437, s.m_wrist1 = 0.871, s.m_wrist2 = 0.805, s.m_wrist3 = 0.261;
  s.r_shoulder = 0.045, s.r_upper = 0.037, s.r_elbow = 0.041, s.r_fore = 0.029, s.r_wrist = 0.032;
  s.big_joint = {800, 160, 56}, s.wrist_joint = {200, 40, 12}, s.armature = 0.05;  // UR3e 관절 토크 56 · 12 N·m
  return s;
}

void ur_joint_range(const std::string& joint, double& lower, double& upper) {
  const double limit = joint == "elbow" ? kPi : 2.0 * kPi;
  lower = -limit, upper = limit;
}

UrArm build_ur_arm(RobotBuilder& b, mjsBody* mount, const std::string& p, const UrArmSpec& s, Vec3 pos, Quat quat) {
  UrArm arm;
  const auto joint = [&](mjsBody* body, const char* name, Vec3 axis, const Motor& motor) {
    double lower = 0, upper = 0;
    ur_joint_range(name, lower, upper);
    b.hinge(body, p + name, axis, lower, upper, s.armature, motor);
    arm.joints.push_back(p + name);
  };
  const double k = s.r_shoulder / 0.06;  // 형상 크기 비 (UR5e = 1)

  // 받침 (base) → 어깨 (shoulder_pan, z)
  mjsBody* base = b.body(mount, p + "base", pos, quat);
  b.inertial(base, s.m_base, {0, 0, 0}, rod(s.m_base, 0.09 * k, 0.075 * k));
  b.geom(base, p + "base_cyl", mjGEOM_CYLINDER, {0.075 * k, 0.045 * k, 0}, {0, 0, 0.045 * k}, {1, 0, 0, 0}, -1.0, kJoint);
  b.geom(base, p + "base_band", mjGEOM_CYLINDER, {0.0765 * k, 0.008 * k, 0}, {0, 0, 0.08 * k}, {1, 0, 0, 0}, -1.0, kBlue, false);
  mjsBody* shoulder = b.body(base, p + "shoulder_link", {0, 0, s.d1});
  b.inertial(shoulder, s.m_shoulder, {0, 0, 0}, rod(s.m_shoulder, 0.12 * k, s.r_shoulder));
  joint(shoulder, "shoulder_pan", {0, 0, 1}, s.big_joint);
  housing(b, shoulder, p + "shoulder_housing", s.r_shoulder, 0.06 * k, {0, 0, -0.04 * k}, {1, 0, 0, 0});

  // 위팔 (shoulder_lift, y) — 관절 하우징 + 관
  mjsBody* upper = b.body(shoulder, p + "upper_arm_link", {0, s.shoulder_y, 0}, kTurnY);
  b.inertial(upper, s.m_upper, {0, 0, s.a2 / 2.0}, rod(s.m_upper, s.a2, s.r_upper));
  joint(upper, "shoulder_lift", {0, 1, 0}, s.big_joint);
  housing(b, upper, p + "lift_housing", s.r_shoulder, 0.06 * k, {0, -0.04 * k, 0}, kAlongY);
  b.geom(upper, p + "upper_tube", mjGEOM_CAPSULE, {s.r_upper, s.a2 / 2.0 - 0.0125 * k, 0}, {0, 0, s.a2 / 2.0}, {1, 0, 0, 0}, -1.0, kLink);

  // 아래팔 (elbow, y)
  mjsBody* fore = b.body(upper, p + "forearm_link", {0, s.forearm_y, s.a2});
  b.inertial(fore, s.m_fore, {0, 0, s.a3 / 2.0}, rod(s.m_fore, s.a3, s.r_fore));
  joint(fore, "elbow", {0, 1, 0}, s.big_joint);
  housing(b, fore, p + "elbow_housing", s.r_elbow, 0.06 * k, {0, 0.08 * k, 0}, kAlongY);
  b.geom(fore, p + "fore_tube", mjGEOM_CAPSULE, {s.r_fore, s.a3 / 2.0 - 0.006 * k, 0}, {0, 0, s.a3 / 2.0}, {1, 0, 0, 0}, -1.0, kLink);

  // 손목 1 (y) · 2 (z) · 3 (y)
  mjsBody* w1 = b.body(fore, p + "wrist_1_link", {0, 0, s.a3}, kTurnY);
  b.inertial(w1, s.m_wrist1, {0, s.wrist1_y, 0}, rod(s.m_wrist1, 0.12 * k, s.r_wrist));
  joint(w1, "wrist_1", {0, 1, 0}, s.wrist_joint);
  housing(b, w1, p + "wrist_1_housing", s.r_wrist, 0.07 * k, {0, 0.05 * k, 0}, kAlongY);
  mjsBody* w2 = b.body(w1, p + "wrist_2_link", {0, s.wrist1_y, 0});
  b.inertial(w2, s.m_wrist2, {0, 0, s.d5}, rod(s.m_wrist2, 0.12 * k, s.r_wrist));
  joint(w2, "wrist_2", {0, 0, 1}, s.wrist_joint);
  housing(b, w2, p + "wrist_2_housing", s.r_wrist, 0.06 * k, {0, 0, 0.04 * k}, {1, 0, 0, 0});
  b.geom(w2, p + "wrist_2_side", mjGEOM_CAPSULE, {s.r_wrist, 0.04 * k, 0}, {0, 0.02 * k, s.d5}, kAlongY, -1.0, kJoint);
  mjsBody* w3 = b.body(w2, p + "wrist_3_link", {0, 0, s.d5});
  b.inertial(w3, s.m_wrist3, {0, s.d6 * 0.77, 0}, rod(s.m_wrist3, 0.04 * k, s.r_wrist));
  joint(w3, "wrist_3", {0, 1, 0}, s.wrist_joint);
  b.geom(w3, p + "flange", mjGEOM_CYLINDER, {s.r_wrist, 0.02 * k, 0}, {0, s.d6 - 0.02 * k, 0}, kAlongY, -1.0, kLink);

  // 도구 플랜지 (플랜지 면, z = 밖으로): 단 쪽이 도구 (그리퍼 · 카메라) 를 여기에 붙인다
  arm.flange = b.body(w3, p + "tool", {0, s.d6, 0}, kTool);
  return arm;
}

}  // namespace scenario
