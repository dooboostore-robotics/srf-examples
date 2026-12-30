#pragma once
// 시각이 붙은 명령 줄 (팔 목표 · 토크), 녹화 읽기, 되틀기. 진짜 역할 · 진짜 팔 · 복제가 같은 명령을 같은 박자로 받는다
#include <array>
#include <string>

#include "simulator/simulation.hpp"
#include "srf_engine/context.hpp"
#include "srf_twin/track.hpp"

namespace manipulator::twin {

inline const std::vector<std::string> kArmJoints{"joint1", "joint2", "joint3", "joint4"};
inline constexpr double kReadingPeriod = 0.05;  // s, 모터 상태는 20 Hz 로 읽힌다 (joint_states 는 100 Hz)

// arm = 맞추기: 관절 하나씩 계단 · 사인, 자세 여럿, 토크 끄고 떨어뜨리기.  check = 채점: 네 관절이 같이 가는 길 (맞추기에 안 쓴다)
//   모르는 이름이면 std::runtime_error
[[nodiscard]] srf_twin::Commands motion(const std::string& name);
[[nodiscard]] srf_twin::Recording read_recording(const std::string& path);  // 못 읽거나 joint_states · 명령이 없으면 std::runtime_error

// 팔의 명령을 듣는 제어기 (arm_command_controller) 를 켜고, first 자세로 가서 seconds 를 쉰다
void settle(sim::Simulation& simulation, const srf_engine::msgs::JointState& first, double seconds);

// 명령을 제때 낸다: play(t) = t 까지의 것을 context 로
class Player {
 public:
  Player(srf_twin::Commands commands, srf_engine::Context& context) : commands_(std::move(commands)), context_(context) {}
  void play(double t);

 private:
  srf_twin::Commands commands_;
  srf_engine::Context& context_;
  std::size_t arm_ = 0, torque_ = 0;
};

// 녹화의 명령을 이 물성의 시뮬 팔에 준다 (잡음 · 카메라 없이, 가장 빨리).  phase (s) = 명령이 모터로 나가는 20 Hz 박자의 어긋남 (녹화로는 모른다)
[[nodiscard]] srf_twin::Response respond(const srf_twin::Recording& recording, const std::string& config, const std::vector<double>& values, const std::string& urdf, double phase);

}  // namespace manipulator::twin
