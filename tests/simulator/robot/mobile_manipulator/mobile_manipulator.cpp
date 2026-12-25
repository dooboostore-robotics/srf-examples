#include "robot/mobile_manipulator/mobile_manipulator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "srf_simulator/physics.hpp"


namespace scenario {

using namespace srf_simulator;
using srf_simulator::robots::universal_robots::build_ur_arm;
using srf_simulator::robots::universal_robots::ur_joint_range;
using srf_simulator::robots::universal_robots::UrArmSpec;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kWheelRadius = 0.10;  // m
constexpr double kHalfTrack = 0.25;    // 구동 바퀴 사이 간격의 반 (m)
constexpr double kWheelGain = 60.0;    // 속도 모터 이득 (N·m / (rad/s))
constexpr double kWheelForce = 60.0;   // N·m
constexpr double kBaseZ = kWheelRadius + 0.05;  // 바닥 상자 가운데 높이 (구동 바퀴 축이 5 cm 아래)
constexpr double kMastHeight = 0.50;            // 바닥 상자 가운데 위 기둥 높이 (m)
constexpr double kSideMount = 0.28;             // 작은 팔 받침 높이 (바닥 상자 가운데 기준, m)

const char* const kUrJoints[] = {"shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"};
const char* const kPrefixes[] = {"arm_", "left_", "right_"};

// 처음 자세 (rad): 큰 팔 = 위팔을 들고 아래팔을 앞으로, 그리퍼는 앞을 향하고 카메라가 그 위. 작은 팔 = 앞쪽 아래로 손을 모은다
const double kMainStand[6] = {0.0, -1.2, 1.6, -0.4, 1.5708, 1.5708};
const double kLeftStand[6] = {0.0, -0.9, 1.9, -1.0, 1.5708, 1.5708};
// 오른팔 = 왼팔의 거울 자세: UR 팔은 좌우가 비대칭 (앞으로 뻗으면 어깨 오프셋이 늘 왼쪽 +y) 이라, 어깨를 뒤로 돌리고 (pan π)
//   위팔을 머리 위로 넘겨 (lift → −π − lift) 팔꿈치를 반전하고 손목1 을 π 돌리면 (손목 오프셋 d5 가 같은 쪽을 향하게) 같은 쪽으로 뻗으면서 오프셋은 바깥 (−y) 으로 간다
const double kRightStand[6] = {3.14159265358979, -3.14159265358979 + 0.9, -1.9, 1.0 - 3.14159265358979, -1.5708, 1.5708};

const UrArmSpec& spec_for(std::size_t arm) {
  static const UrArmSpec big = UrArmSpec::ur5e(), small = UrArmSpec::ur3e();
  return arm == 0 ? big : small;
}
const ArmToolSpec& tool_for(std::size_t arm) {
  static const ArmToolSpec big = ArmToolSpec::robotiq_2f85_d435(), small = ArmToolSpec::small_d405();
  return arm == 0 ? big : small;
}

// 이름 → (한계, 처음 값)
struct Range {
  double lower, upper, stand;
};
const std::map<std::string, Range>& ranges() {
  static const std::map<std::string, Range> table = [] {
    std::map<std::string, Range> out;
    for (std::size_t arm = 0; arm < 3; ++arm) {
      for (std::size_t j = 0; j < 6; ++j) {
        Range r{};
        ur_joint_range(kUrJoints[j], r.lower, r.upper);
        r.stand = arm == 0 ? kMainStand[j] : arm == 1 ? kLeftStand[j] : kRightStand[j];
        out[std::string(kPrefixes[arm]) + kUrJoints[j]] = r;
      }
      out[std::string(kPrefixes[arm]) + "gripper"] = {0.0, tool_for(arm).finger_stroke, tool_for(arm).finger_stroke * 0.6};
    }
    return out;
  }();
  return table;
}

const Look kBodyShell{{0.93, 0.93, 0.92}, "plastic", 0.4, 0.45};
const Look kMast{{0.80, 0.81, 0.83}, "brushed_metal", 0.3, 0.6};
const Look kDark{{0.2, 0.2, 0.22}, "plastic", 0.3, 0.3};
const Look kTire{{0.85, 0.85, 0.85}, "rubber", 0.08, 0.1};
const Look kHub{{0.7, 0.72, 0.75}, "brushed_metal", 0.1, 0.7};

}  // namespace

const std::vector<std::string>& MobileManipulator::joint_names() {
  static const std::vector<std::string> names = [] {
    std::vector<std::string> list;
    for (const char* prefix : kPrefixes) {
      for (const char* joint : kUrJoints) list.push_back(std::string(prefix) + joint);
      list.push_back(std::string(prefix) + "gripper");
    }
    return list;
  }();
  return names;
}

MobileManipulator::JointLimit MobileManipulator::joint_limit(const std::string& joint) {
  const auto found = ranges().find(joint);
  if (found == ranges().end()) return {};
  return {found->second.lower, found->second.upper, found->second.stand};
}

std::string MobileManipulator::arm_prefix(Camera arm) { return kPrefixes[static_cast<std::size_t>(arm)]; }
double MobileManipulator::camera_vertical_fov_deg(Camera camera) { return tool_for(static_cast<std::size_t>(camera)).camera_vertical_fov_deg; }

MobileManipulator::MobileManipulator() {
  radius = 0.35;
  height = 1.3;
  mass = 130.0;
  movable = false;
  body = "mm_base";  // 3D 물리에서 이 로봇의 뿌리 몸 (World::sync 가 pose · z 를 옮긴다)
  for (const auto& [name, range] : ranges()) target_[name] = range.stand;
}

void MobileManipulator::attach_physics(Physics& physics) {
  attached_ = true;
  RobotBuilder b(physics.spec(), geoms_);

  mjsBody* base = b.body(physics.world_body(), "mm_base", {pose.x, pose.y, kBaseZ}, {std::cos(pose.theta / 2.0), 0, 0, std::sin(pose.theta / 2.0)});
  mjs_setString(mjs_addFreeJoint(base)->name, "mm_free");  // 이름 — 다시 컴파일할 때 상태를 이름으로 옮긴다
  // 바닥: 배터리를 품은 무거운 상자 (UR5e 가 팔을 뻗어도 넘어지지 않게) + 위 덮개 + 둘레 고무 범퍼
  b.geom(base, "base_box", mjGEOM_BOX, {0.30, 0.20, 0.05}, {0, 0, 0}, {1, 0, 0, 0}, 75.0, kBodyShell);
  b.geom(base, "base_cover", mjGEOM_BOX, {0.27, 0.17, 0.006}, {0, 0, 0.056}, {1, 0, 0, 0}, 0.5, kDark, false);
  b.geom(base, "bumper_front", mjGEOM_CAPSULE, {0.018, 0.19, 0}, {0.30, 0, -0.02}, {1, 1, 0, 0}, 0.3, kTire);
  b.geom(base, "bumper_rear", mjGEOM_CAPSULE, {0.018, 0.19, 0}, {-0.30, 0, -0.02}, {1, 1, 0, 0}, 0.3, kTire);
  // 기둥 + 양옆 받침 (작은 팔 자리)
  b.geom(base, "mast", mjGEOM_BOX, {0.08, 0.10, kMastHeight / 2.0}, {-0.05, 0, kMastHeight / 2.0}, {1, 0, 0, 0}, 8.0, kMast);
  b.geom(base, "mast_top", mjGEOM_BOX, {0.11, 0.11, 0.012}, {0, 0, kMastHeight - 0.012}, {1, 0, 0, 0}, 0.8, kDark);
  for (const double sign : {1.0, -1.0}) {
    b.geom(base, sign > 0 ? "bracket_l" : "bracket_r", mjGEOM_BOX, {0.07, 0.07, 0.012}, {0.0, sign * 0.17, kSideMount - 0.012}, {1, 0, 0, 0}, 0.8, kDark);
  }
  b.imu(base, "base_imu");
  // 보조 바퀴: 마찰 없는 구 (앞 · 뒤)
  for (const double cx : {0.24, -0.24}) {
    mjsGeom* caster = b.geom(base, cx > 0 ? "caster_front" : "caster_rear", mjGEOM_SPHERE, {0.03, 0, 0}, {cx, 0, -(kBaseZ - 0.03)}, {1, 0, 0, 0}, 0.3, kDark);
    caster->friction[0] = 0.01;
    caster->priority = 1;  // 접촉 마찰은 두 면 중 큰 값이라 priority 로 이 면의 값을 쓰게 한다
  }
  // 구동 바퀴: 바닥 양옆, 축은 y, 속도 모터. 타이어 (고무) + 바퀴통 (금속)
  for (const double sign : {1.0, -1.0}) {
    const std::string name = sign > 0 ? "wheel_left" : "wheel_right";
    mjsBody* wheel = b.body(base, name + "_link", {0, sign * kHalfTrack, -0.05});
    b.wheel(wheel, name, {0, 1, 0}, kWheelGain, kWheelForce);
    mjsGeom* tire = b.geom(wheel, name + "_tire", mjGEOM_CYLINDER, {kWheelRadius, 0.03, 0}, {0, 0, 0}, {1, 1, 0, 0}, 2.0, kTire);
    tire->friction[0] = 1.2;
    b.geom(wheel, name + "_hub", mjGEOM_CYLINDER, {kWheelRadius * 0.55, 0.031, 0}, {0, 0, 0}, {1, 1, 0, 0}, 0.0, kHub, false);
  }

  // 팔 셋: 큰 팔 (UR5e) = 기둥 위, 작은 팔 (UR3e) = 양옆 받침 위
  const Vec3 mounts[3] = {{0, 0, kMastHeight}, {0.0, 0.17, kSideMount}, {0.0, -0.17, kSideMount}};
  for (std::size_t i = 0; i < 3; ++i) {  // UR 팔 (srf-simulator) + 이 로봇의 도구 (그리퍼 · 카메라) 를 플랜지에
    const auto arm = build_ur_arm(b, base, kPrefixes[i], spec_for(i), mounts[i]);
    arms_[i] = build_arm_tool(b, arm.flange, kPrefixes[i], tool_for(i), spec_for(i).scale());
  }

  physics.changed();
  std::string error;
  if (!physics.compile(error)) std::fprintf(stderr, "[mobile_manipulator] MuJoCo 컴파일 실패: %s\n", error.c_str());
}

void MobileManipulator::tick(double time, double dt) {
  if (dt <= 0.0) return;
  Physics* physics = world != nullptr ? world->physics() : nullptr;
  if (physics == nullptr) return;
  if (!attached_) attach_physics(*physics);
  const mjModel* model = physics->model();
  mjData* data = physics->data();
  if (model == nullptr || data == nullptr) return;

  std::unique_lock<std::mutex> lock(mutex_);
  drive();
  if (const int left = physics->actuator("wheel_left"); left >= 0) data->ctrl[left] = wheel_target_[0];
  if (const int right = physics->actuator("wheel_right"); right >= 0) data->ctrl[right] = wheel_target_[1];
  for (const auto& [name, value] : target_) {
    if (const int id = physics->actuator(name); id >= 0) data->ctrl[id] = value;
    for (const char* finger : {"_a", "_b"}) {  // 그리퍼: 손가락 둘이 같은 값
      if (const int id = physics->actuator(name + finger); id >= 0) data->ctrl[id] = value;
    }
  }
  // 읽는 쪽 (화면 · 센서 구독) 을 위한 복사 — 이 로봇을 만지는 것은 시뮬레이션 스레드뿐이라 여기서 한 번에 갱신한다
  for (const auto& name : joint_names()) {
    const int id = physics->joint(name) >= 0 ? physics->joint(name) : physics->joint(name + "_a");  // 그리퍼는 손가락 a 의 값
    if (id >= 0) joints_[name] = data->qpos[model->jnt_qposadr[id]];
  }
  if (const int root = physics->body("mm_base"); root >= 0) {
    for (int j = 0; j < model->njnt; ++j) {
      if (model->body_rootid[model->jnt_bodyid[j]] != root) continue;
      if (model->jnt_type[j] != mjJNT_HINGE && model->jnt_type[j] != mjJNT_SLIDE) continue;
      all_joints_[mj_id2name(model, mjOBJ_JOINT, j)] = data->qpos[model->jnt_qposadr[j]];
    }
  }
  const auto read_sensor = [&](const char* sensor_name, std::array<double, 3>& out) {
    const int id = mj_name2id(model, mjOBJ_SENSOR, sensor_name);
    if (id < 0) return;
    for (int i = 0; i < 3; ++i) out[static_cast<std::size_t>(i)] = data->sensordata[model->sensor_adr[id] + i];
  };
  read_sensor("base_imu_accel", imu_.accel);
  read_sensor("base_imu_gyro", imu_.gyro);
  for (std::size_t i = 0; i < 3; ++i) {
    if (const int id = mj_name2id(model, mjOBJ_SITE, arms_[i].camera.c_str()); id >= 0) {
      const mjtNum* p = data->site_xpos + 3 * id;
      const mjtNum* r = data->site_xmat + 9 * id;  // 열 = 사이트의 x (보는 쪽) · y · z (화면 위) 가 월드에서 가리키는 쪽
      // 광학 프레임: x = −y_site (오른쪽), y = −z_site (아래), z = x_site (앞)
      const mjtNum m[9] = {-r[1], -r[2], r[0], -r[4], -r[5], r[3], -r[7], -r[8], r[6]};
      mjtNum q[4];
      mju_mat2Quat(q, m);
      cameras_[i].translation = {p[0], p[1], p[2]};
      cameras_[i].rotation = {q[1], q[2], q[3], q[0]};
    }
    const std::string tips[2] = {arms_[i].tip_a, arms_[i].tip_b};
    for (std::size_t t = 0; t < 2; ++t) {
      if (const int id = mj_name2id(model, mjOBJ_SITE, tips[t].c_str()); id >= 0) {
        tips_[i][t] = {data->site_xpos[3 * id], data->site_xpos[3 * id + 1], data->site_xpos[3 * id + 2]};
      }
    }
  }
  if (const int base = physics->body("mm_base"); base >= 0) {
    base_height_ = data->xpos[3 * base + 2];
    upright_ = data->xmat[9 * base + 8];  // 바닥 z 축의 월드 z 성분
  }
  visuals_.clear();
  for (const auto& v : geoms_) {
    const int id = mj_name2id(model, mjOBJ_GEOM, v.geom.c_str());
    if (id < 0) continue;
    RobotVisual visual;
    visual.type = v.type;
    visual.size = v.size;
    visual.radius = v.radius;
    visual.length = v.length;
    visual.color = v.look.color;
    visual.texture = v.look.texture;
    visual.texture_size = v.look.texture_size;
    visual.gloss = v.look.gloss;
    const mjtNum* p = data->geom_xpos + 3 * id;
    mjtNum q[4];
    mju_mat2Quat(q, data->geom_xmat + 9 * id);
    visual.transform.translation = {p[0], p[1], p[2]};
    visual.transform.rotation = {q[1], q[2], q[3], q[0]};
    visuals_.push_back(visual);
  }
  lock.unlock();  // 카메라 시뮬은 콜백 안에서 관절값을 읽는다 (mutex_)
  camera_accum_ += dt;
  if (camera_accum_ + 1e-12 >= kCameraPeriod) {
    camera_accum_ = std::fmod(camera_accum_, kCameraPeriod);
    for (const auto& mount : mounts_) mount->fire(time);
  }
}

void MobileManipulator::WristCamera::set_camera_callback(const void* camera, std::function<void(double)> callback) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (callback) callbacks_[camera] = std::move(callback);
  else callbacks_.erase(camera);
}

void MobileManipulator::WristCamera::fire(double time) const {
  std::map<const void*, std::function<void(double)>> callbacks;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    callbacks = callbacks_;
  }
  for (const auto& [camera, callback] : callbacks) callback(time);
}

std::map<std::string, double> MobileManipulator::WristCamera::joint_positions() const {
  const auto states = robot_.joint_states();
  std::map<std::string, double> out;
  for (std::size_t i = 0; i < states.name.size() && i < states.position.size(); ++i) out[states.name[i]] = states.position[i];
  return out;
}

void MobileManipulator::move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) {
  std::lock_guard<std::mutex> lock(mutex_);
  pose = new_pose;
  z = new_z;
  velocity = {0.0, 0.0};
  command_ = {};
  for (const auto& [name, range] : ranges()) target_[name] = range.stand;
  Physics* physics = world != nullptr ? world->physics() : nullptr;
  if (physics == nullptr || !attached_) return;
  srf_simulator::Pose3D placed;
  placed.x = new_pose.x, placed.y = new_pose.y, placed.z = new_z;
  placed.q = {std::cos(new_pose.theta / 2.0), 0.0, 0.0, std::sin(new_pose.theta / 2.0)};
  physics->place(body, placed);
}

void MobileManipulator::set_command(const srf_engine::msgs::Twist& command) {
  std::lock_guard<std::mutex> lock(mutex_);
  command_ = command;
}

srf_engine::msgs::Twist MobileManipulator::command() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return command_;
}

// 바퀴 각속도 (rad/s): 차동 구동. 앞으로 가려면 두 바퀴 모두 +y 축 회전 (윗면이 앞으로)
void MobileManipulator::drive() {
  const double vx = std::clamp(command_.linear.x, -kMaxBackward, kMaxForward);
  const double wz = std::clamp(command_.angular.z, -kMaxTurn, kMaxTurn);
  wheel_target_[0] = (vx - wz * kHalfTrack) / kWheelRadius;  // 왼쪽
  wheel_target_[1] = (vx + wz * kHalfTrack) / kWheelRadius;  // 오른쪽
}

void MobileManipulator::set_joint_target(const std::string& joint, double value) {
  const auto found = ranges().find(joint);
  if (found == ranges().end()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  target_[joint] = std::clamp(value, found->second.lower, found->second.upper);
}

std::map<std::string, double> MobileManipulator::joint_positions() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return joints_;
}

srf_engine::msgs::JointState MobileManipulator::joint_states() const {
  srf_engine::msgs::JointState out;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& [name, value] : all_joints_) {
    out.name.push_back(name);
    out.position.push_back(value);
  }
  return out;
}

ImuReading MobileManipulator::imu() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return imu_;
}

srf_engine::msgs::Transform MobileManipulator::camera_optical_pose(Camera camera) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return cameras_[static_cast<std::size_t>(camera)];
}

std::array<srf_engine::msgs::Vector3, 2> MobileManipulator::fingertips(Camera arm) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return tips_[static_cast<std::size_t>(arm)];
}

double MobileManipulator::camera_tilt_deg(Camera camera) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return arms_[static_cast<std::size_t>(camera)].camera_tilt_deg;
}

double MobileManipulator::base_height() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return base_height_;
}

double MobileManipulator::upright() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return upright_;
}

RobotState MobileManipulator::state() const {
  RobotState state;
  std::lock_guard<std::mutex> lock(mutex_);
  state.joints = joints_;
  state.visuals = visuals_;
  return state;
}

}  // namespace scenario
