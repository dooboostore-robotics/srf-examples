#pragma once
// 녹화의 팔로워 명령 (arm_joint_command · cmd_vel) 을 시뮬 팔로워에 같은 박자로 되틀어, 관절과 바퀴가 녹화와 얼마나 다르게 움직이는지 잰다.
//   녹화는 시뮬 것이든 실물 것이든 같은 토픽이면 된다 (실물 녹화를 넣으면 실물 ↔ 시뮬 차이가 나온다)
#include <map>
#include <string>

#include "motion.hpp"
#include "simulation.hpp"
#include "srf_twin/track.hpp"

namespace physical_ai::sim {

// 녹화의 명령을 시뮬 로봇에 준다.
//   phase (s): 명령이 팔로 나가는 20 Hz 박자의 어긋남 (녹화로는 모른다)
srf_twin::Response respond(const srf_twin::Recording& recording, SimulationOptions options, double phase = 0.0);

struct ReplayReport {
  double seconds = 0.0;
  std::size_t arm_commands = 0, base_commands = 0, samples = 0;
  std::map<std::string, srf_twin::Spread> position;                     // 관절 이름 → 시뮬 − 녹화 (rad, 그리퍼 m)
  std::map<std::string, srf_twin::Spread> wheel_velocity;               // rad/s
  srf_engine::msgs::Pose2D recorded_moved, simulated_moved;   // odom 으로 간 자리 (출발 자리에서)
  std::string text() const;
};

// 못 읽거나 필요한 토픽이 없으면 std::runtime_error. options 는 desk · status_period … (리더는 없다)
//   command_delay (s): 명령을 이만큼 늦게 준다 — 도구가 차이를 잡는지 볼 때 · 실물의 통신 지연을 흉내 낼 때
ReplayReport replay(const std::string& bag, SimulationOptions options = {}, double command_delay = 0.0);

}  // namespace physical_ai::sim
