#pragma once
// 시각이 붙은 명령 줄 (팔 목표 · cmd_vel · 팔 토크) 과 녹화 읽기. 진짜 역할 (truth) · 진짜 로봇 (네트워크) · 복제가 같은 명령을 같은 박자로 받는다
#include <string>
#include <utility>

#include "robot/hand_guided_turtlebot.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_twin/track.hpp"

namespace physical_ai::sim {

srf_twin::Recording read_recording(const std::string& path);  // 못 읽거나 joint_states · 명령이 없으면 std::runtime_error

// 명령을 제때 낸다: play(t) = t 까지의 것을 context 로
class Player {
 public:
  Player(srf_twin::Commands commands, srf_engine::Context& context) : commands_(std::move(commands)), context_(context) {}
  void play(double t);

 private:
  srf_twin::Commands commands_;
  srf_engine::Context& context_;
  std::size_t arm_ = 0, base_ = 0, torque_ = 0;
};

using Joints = HandGuidedTurtleBot::Joints;
srf_engine::msgs::JointState arm_command(const Joints& joints);

// 맞추기 동작 (책상 없는 바닥, 앞뒤 1 m): arm = 관절 하나씩 계단 · 사인, 자세 여럿, 토크 끄고 떨어뜨리기, 그리퍼. base = 바퀴 계단 · 직진 · 제자리 돌기
//   curve = 굽은 길 (맞추기에 안 쓴다 — 채점). 모르는 이름이면 std::runtime_error
srf_twin::Commands motion(const std::string& name);

}  // namespace physical_ai::sim
