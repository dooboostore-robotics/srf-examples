#pragma once
// 사람 손이 잡을 수 있는 터틀봇 + 팔 (리더). 손 = 몸과 관절에 주는 외력: 목표로 끄는 용수철 + 감쇠 + 팔 무게 받치기. 모터와는 따로다 —
//   토크가 켜져 있으면 모터와 싸우고 (실물처럼), 손을 놓으면 (guide(nullopt)) 힘 빠진 팔은 중력으로 처진다.
#include <array>
#include <cmath>
#include <optional>
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp"

namespace physical_ai::sim {

struct Hand {
  srf_simulator::robots::robotis::TurtleBot3Manipulation::Joints arm{};  // joint1 ~ 4 (rad), 그리퍼 (m)
  std::optional<srf_engine::msgs::Pose2D> base;                          // 몸을 미는 목표 (월드). 없으면 팔만 잡는다
};

class HandGuidedTurtleBot final : public srf_simulator::robots::robotis::TurtleBot3Manipulation {
 public:
  using TurtleBot3Manipulation::TurtleBot3Manipulation;

  void guide(const std::optional<Hand>& hand) { hand_ = hand; }  // 시뮬레이션 스레드

 protected:
  void tick_parts(srf_simulator::Physics* physics, double time, double dt) override {
    TurtleBot3Manipulation::tick_parts(physics, time, dt);
    if (physics == nullptr || physics->model() == nullptr) return;
    const mjModel* m = physics->model();
    mjData* d = physics->data();
    const auto pull = [&](const char* name, double target, double stiffness, double damping) {
      const int j = physics->joint(name_prefix() + name);
      if (j < 0) return;
      const int dof = m->jnt_dofadr[j];
      d->qfrc_applied[dof] = hand_ ? stiffness * (target - d->qpos[m->jnt_qposadr[j]]) - damping * d->qvel[dof] + d->qfrc_bias[dof] : 0.0;
    };
    const Joints arm = hand_ ? hand_->arm : Joints{};
    pull("joint1", arm[0], 20.0, 0.6), pull("joint2", arm[1], 20.0, 0.6), pull("joint3", arm[2], 20.0, 0.6), pull("joint4", arm[3], 20.0, 0.6);
    pull("gripper_left_joint", arm[4], 40.0, 0.8), pull("gripper_right_joint", arm[4], 40.0, 0.8);

    const int root = physics->body(name_prefix() + "base_footprint");
    if (root < 0) return;
    mjtNum* force = d->xfrc_applied + 6 * root;  // 힘 x y z, 토크 x y z (월드)
    for (int i = 0; i < 6; ++i) force[i] = 0.0;
    if (!hand_ || !hand_->base) {
      last_base_.reset();
      return;
    }
    const auto& to = *hand_->base;
    const auto from = last_base_.value_or(to);
    last_base_ = to;
    const mjtNum* v = d->qvel + m->jnt_dofadr[m->body_jntadr[root]];
    const auto turn = [](double angle) { return std::remainder(angle, 2.0 * 3.14159265358979323846); };
    force[0] = 400.0 * (to.x - pose.x) + 150.0 * ((to.x - from.x) / dt - v[0]);
    force[1] = 400.0 * (to.y - pose.y) + 150.0 * ((to.y - from.y) / dt - v[1]);
    force[5] = 20.0 * turn(to.theta - pose.theta) + 4.0 * (turn(to.theta - from.theta) / dt - v[5]);
  }

 private:
  std::optional<Hand> hand_;
  std::optional<srf_engine::msgs::Pose2D> last_base_;
};

}  // namespace physical_ai::sim
