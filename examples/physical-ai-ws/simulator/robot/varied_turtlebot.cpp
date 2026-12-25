#include "robot/varied_turtlebot.hpp"

#include <algorithm>
#include <cmath>

namespace physical_ai::sim {

namespace {
double step_of(double value, double step) { return std::round(value / step) * step; }
constexpr double kTick = 2.0 * 3.14159265358979323846 / 4096.0;           // rad — XM430 각 한 칸
constexpr double kSpeedTick = 0.229 * 2.0 * 3.14159265358979323846 / 60;  // rad/s
constexpr double kCurrentTick = 0.00269 * 1.8;                            // N·m — 전류 한 칸 (2.69 mA) 을 시뮬 OpenCR 의 토크 상수 (1.8 N·m/A) 로
}  // namespace

void VariedTurtleBot::set_physics(const RobotPhysics& physics, bool registers, const Unmodeled& unmodeled) {
  physics_ = physics, registers_ = registers, unmodeled_ = unmodeled;
}

void VariedTurtleBot::prepare_body(mjSpec* robot) {
  Base::prepare_body(robot);
  if (!physics_) return;
  const RobotPhysics& p = *physics_;
  const auto scale = [&](const char* link, double by) {
    mjsBody* body = mjs_findBody(robot, link);
    if (body == nullptr) return;
    body->mass *= by;
    for (double& v : body->inertia) v *= by;
    if (std::isfinite(body->fullinertia[0])) for (double& v : body->fullinertia) v *= by;
  };
  scale("base_link", p[kBaseMass]);
  for (const char* link : {"link2", "link3", "link4"}) scale(link, p[kArmMass]);
  for (const char* link : {"link5", "wrist_bracket", "camera_link", "gripper_left_link", "gripper_right_link"}) scale(link, p[kGripperMass]);

  const auto wheel = [&](const char* link, double radius, double side) {
    mjsBody* body = mjs_findBody(robot, link);
    if (body == nullptr) return;
    body->pos[1] = side * p[kWheelGap] / 2.0;
    if (mjsGeom* g = mjs_asGeom(mjs_firstChild(body, mjOBJ_GEOM, false))) {
      body->pos[2] += radius - g->size[0];  // 바닥 높이는 그대로: 안 그러면 0.03 mm 차이로 바퀴와 뒤 볼의 무게 나눔이 바뀌어 미끄러짐이 튄다 (딱딱한 바닥의 산물)
      g->type = mjGEOM_ELLIPSOID, g->size[2] = g->size[1], g->size[1] = radius;  // 둥근 바퀴면: 원통은 닿는 자리가 폭 (18 mm) 의 두 끝을 오가 몸 자리가 튄다
      g->size[0] = radius;
      g->friction[0] = p[kFloorFriction];
      g->priority = 1;  // MuJoCo 는 두 형상의 큰 마찰을 쓴다 — 바퀴 값이 그대로 서게
    }
  };
  wheel("wheel_left_link", p[kWheelLeftRadius], 1.0), wheel("wheel_right_link", p[kWheelRightRadius], -1.0);

  const auto joint = [&](const char* name) { return mjs_asJoint(mjs_findElement(robot, mjOBJ_JOINT, name)); };
  for (const char* name : {"wheel_left_joint", "wheel_right_joint"})
    if (mjsJoint* j = joint(name)) j->damping = p[kWheelDamping];
  const char* arm[] = {"joint1", "joint2", "joint3", "joint4"};
  for (std::size_t i = 0; i < 4; ++i)
    if (mjsJoint* j = joint(arm[i])) j->damping = p[kDamping1 + i], j->frictionloss = p[kFriction1 + i];
}

void VariedTurtleBot::add_motors(mjSpec* world) {
  Base::add_motors(world);
  if (!physics_) return;
  const RobotPhysics& p = *physics_;
  const auto motor = [&](const std::string& name) { return mjs_asActuator(mjs_findElement(world, mjOBJ_ACTUATOR, (name_prefix() + name).c_str())); };
  for (std::size_t i = 0; i < 4; ++i) {
    mjsActuator* a = motor("joint" + std::to_string(i + 1));
    if (a == nullptr) continue;
    const double by = p[kGain1 + i] / a->gainprm[0];  // 속도 항도 같은 비율 (같은 모터 · 전압)
    a->gainprm[0] *= by, a->biasprm[1] *= by, a->biasprm[2] *= by;
    a->forcerange[0] = -p[kArmTorqueLimit], a->forcerange[1] = p[kArmTorqueLimit];
  }
  for (const char* name : {"gripper_left", "gripper_right"})
    if (mjsActuator* a = motor(name)) a->forcerange[0] = -p[kGripForce], a->forcerange[1] = p[kGripForce];
}

void VariedTurtleBot::tick(double time, double dt) {
  for (;;) {
    std::function<void()> command;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      now_ = time;
      // 늦음 0 이면 앞 걸음에 온 명령이 이번 걸음에 듣는다 (물리값이 없는 로봇과 같다)
      if (commands_.empty() || commands_.front().first > time - dt + 1e-6) break;
      command = std::move(commands_.front().second);
      commands_.pop_front();
    }
    command();
  }
  Base::tick(time, dt);
}

void VariedTurtleBot::tick_parts(srf_simulator::Physics* physics, double time, double dt) {
  Base::tick_parts(physics, time, dt);
  if (physics == nullptr || physics->model() == nullptr || (unmodeled_.backlash == 0.0 && unmodeled_.heat_fade == 0.0)) return;
  mjModel* m = const_cast<mjModel*>(physics->model());
  mjData* d = physics->data();
  const double fade = 1.0 - unmodeled_.heat_fade * (1.0 - std::exp(-time / unmodeled_.heat_seconds));
  for (const char* name : {"joint1", "joint2", "joint3", "joint4", "wheel_left", "wheel_right"}) {
    const int a = physics->actuator(name_prefix() + name);
    if (a < 0) continue;
    m->actuator_gainprm[mjNGAIN * a] *= fade;  // Base::tick 이 매 걸음 명세의 값으로 되돌려 놓는다 (enable_actuator)
    for (int k = 0; k < 3; ++k) m->actuator_biasprm[mjNBIAS * a + k] *= fade;
    if (name[0] != 'j') continue;
    const double q = d->qpos[m->jnt_qposadr[physics->joint(name_prefix() + name)]], error = d->ctrl[a] - q;
    d->ctrl[a] = q + std::copysign(std::max(0.0, std::abs(error) - unmodeled_.backlash), error);  // 이가 뜬 만큼은 힘이 안 간다
  }
}

void VariedTurtleBot::sync(const srf_simulator::Physics& physics) {
  Base::sync(physics);
  if (!physics_) return;
  Sample sample;
  sample.wheels = {Base::left_position(), Base::right_position(), Base::left_velocity(), Base::right_velocity()};
  sample.arm = Base::arm_state();
  std::lock_guard<std::mutex> lock(mutex_);
  sample.time = now_;
  samples_.push_back(std::move(sample));
  while (samples_.size() > 2 && samples_[1].time <= now_ - (*physics_)[kStatusDelay]) samples_.pop_front();
}

void VariedTurtleBot::later(std::function<void()> command) {
  std::lock_guard<std::mutex> lock(mutex_);
  commands_.emplace_back(now_ + (*physics_)[kCommandDelay], std::move(command));
}

void VariedTurtleBot::set_command(const srf_engine::msgs::Twist& command) {
  if (!physics_) return Base::set_command(command);
  const double gap = robot().drive->wheel_separation, half = gap / 2.0;
  const double left = (command.linear.x - command.angular.z * half) * (*physics_)[kWheelLeftRatio];
  const double right = (command.linear.x + command.angular.z * half) * (*physics_)[kWheelRightRatio];
  srf_engine::msgs::Twist actual;
  actual.linear.x = (left + right) / 2.0, actual.angular.z = (right - left) / gap;
  later([this, actual] { Base::set_command(actual); });
}

void VariedTurtleBot::set_wheel_torque(bool enabled) {
  if (!physics_) return Base::set_wheel_torque(enabled);
  later([this, enabled] { Base::set_wheel_torque(enabled); });
}

void VariedTurtleBot::set_arm_command(const std::vector<double>& target) {
  if (!physics_) return Base::set_arm_command(target);
  auto actual = target;
  for (std::size_t i = 0; i < 4 && i < actual.size(); ++i) actual[i] -= (*physics_)[kZero1 + i];
  later([this, actual] { Base::set_arm_command(actual); });
}

void VariedTurtleBot::set_arm_torque(bool enabled) {
  if (!physics_) return Base::set_arm_torque(enabled);
  later([this, enabled] { Base::set_arm_torque(enabled); });
}

std::optional<std::pair<const VariedTurtleBot::Sample*, const VariedTurtleBot::Sample*>> VariedTurtleBot::delayed(double& mix) const {
  if (samples_.empty()) return std::nullopt;
  const Sample& a = samples_.front();
  const Sample& b = samples_.size() > 1 ? samples_[1] : a;
  mix = b.time > a.time ? std::clamp((now_ - (*physics_)[kStatusDelay] - a.time) / (b.time - a.time), 0.0, 1.0) : 0.0;
  return std::pair{&a, &b};
}

double VariedTurtleBot::wheel(std::size_t i) const {
  std::lock_guard<std::mutex> lock(mutex_);
  double mix = 0.0;
  const auto at = delayed(mix);
  if (!at) return 0.0;
  const double value = at->first->wheels[i] * (1.0 - mix) + at->second->wheels[i] * mix;
  return registers_ ? step_of(value, i < 2 ? kTick : kSpeedTick) : value;
}

srf_simulator::mounts::ArmState VariedTurtleBot::arm_state() const {
  if (!physics_) return Base::arm_state();
  std::lock_guard<std::mutex> lock(mutex_);
  double mix = 0.0;
  const auto at = delayed(mix);
  if (!at) return Base::arm_state();
  auto out = at->second->arm;
  const auto blend = [&](std::vector<double>& to, const std::vector<double>& from) {
    for (std::size_t i = 0; i < to.size(); ++i) to[i] = from[i] * (1.0 - mix) + to[i] * mix;
  };
  blend(out.position, at->first->arm.position), blend(out.velocity, at->first->arm.velocity), blend(out.effort, at->first->arm.effort);
  for (std::size_t i = 0; i < 4 && i < out.position.size(); ++i) {
    out.position[i] += (*physics_)[kZero1 + i];
    out.effort[i] *= (*physics_)[kCurrentRatio];
    if (registers_) out.position[i] = step_of(out.position[i], kTick), out.velocity[i] = step_of(out.velocity[i], kSpeedTick), out.effort[i] = step_of(out.effort[i], kCurrentTick);
  }
  return out;
}

}  // namespace physical_ai::sim
