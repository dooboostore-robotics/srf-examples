#pragma once
// 시험 한 판: 따라가기 오차 · 지연 · 집기 · 바퀴 어긋남을 숫자로. 시험 (tests/) 과 숫자 표 (tools/trial.cpp) 가 같이 쓴다.
#include <array>
#include <memory>
#include <string>
#include <vector>

#include "operator.hpp"
#include "simulation.hpp"

namespace physical_ai::sim {

// 값들의 중앙값 · 95 % · 최대 (크기)
struct Spread {
  double median = 0.0, p95 = 0.0, max = 0.0;
};
[[nodiscard]] Spread spread(std::vector<double> values);
[[nodiscard]] srf_engine::msgs::Pose2D relative(const srf_engine::msgs::Pose2D& from, const srf_engine::msgs::Pose2D& to);  // from 에서 본 to

// 같은 간격 (0.01 s) 으로 잰 리더 · 팔로워 관절
struct Tracking {
  std::vector<Joints> leader, follower;
  std::vector<std::size_t> first;  // 그 값이 든 판의 첫 순번 — 늦음을 볼 때 앞 판의 끝과 견주지 않게

  void add(Simulation& sim);
  void append(const Tracking& other);  // 다른 판을 뒤에 잇는다
  // 팔로워가 리더보다 lag 걸음 늦다고 보고 관절 joint 의 어긋남
  [[nodiscard]] Spread error(std::size_t joint, std::size_t lag = 0) const;
  // 어긋남 (제곱 평균) 이 가장 작은 늦음 (걸음). 그 관절이 거의 안 움직였으면 -1
  [[nodiscard]] int lag(std::size_t joint) const;
};

struct Drift {  // 출발 자리에서 본 팔로워의 끝 자리 − 리더의 끝 자리 (시뮬 진실). x = 가는 쪽
  double x = 0.0, y = 0.0, yaw = 0.0;
};

struct Trial {
  std::string error;     // 켜기 · 맞추기에 실패한 까닭
  bool picked = false;   // 집을 물체가 책상에서 5 cm 넘게 들려 끝까지 쥐여 있다
  double lifted = 0.0;   // m
  Tracking tracking;     // 1:1 로 따라간 동안
  Drift drift;
  srf_engine::msgs::Pose2D leader_moved;  // 리더가 실제로 간 자리 (출발 자리에서)
  srf_engine::msgs::Pose2D leader_odom, follower_odom;  // 바퀴가 말하는 자리 (odom, 켠 자리에서)
  double commanded_distance = 0.0, commanded_turn = 0.0;  // 팔로워에 준 cmd_vel 을 시간으로 더한 것 (m, rad)
};

// Arm = 책상 앞에서 팔만 · Blind = 0.5 m 뒤 (15° 튼 길) 에서 밀고 와서, 팔로워가 어디 섰는지 안 보고 집기 · Look = 와서 팔로워가 선 자리를 보고 (눈어림 5 mm · 1°) 겨눠 집기
//   물체 자리 · 놓은 자리의 어긋남 (사람이 놓는 오차: 3 mm · 0.5°) 이 seed 로 다르다. options 는 seed · 자리를 뺀 나머지 (녹화 · 주기 · 카메라 …) 를 그대로 쓴다
enum class Pick { Arm, Blind, Look };
Trial run_pick(std::uint32_t seed, Pick pick, SimulationOptions options = {});
// 책상 없이 몸만: 밀어서 distance m 곧게 (turn == 0) · 제자리에서 turn rad. 미는 빠르기가 seed 로 다르다 (0.7 ~ 1.2 배)
//   speed = 미는 평균 빠르기 (m/s, 가장 빠를 때는 그 1.5 배). 토크를 끈 바퀴도 시뮬에서는 뻑뻑해서 (감쇠 0.05 N·m·s/rad) 0.12 m/s 를 넘겨 밀면 굴러가지 않고 끌린다
Trial run_drive(std::uint32_t seed, double distance, double turn, double speed = 0.07, SimulationOptions options = {});

// run_pick 의 판을 짠다 — 시뮬레이터 (main.cpp) 의 --hand 도 같은 판이다
struct PickSetup {
  SimulationOptions options;
  srf_engine::msgs::Pose2D target;  // 월드
  std::vector<KeyFrame> script;
  bool push = false;
  std::function<std::vector<KeyFrame>(Simulation&)> look;  // Operator 의 look
};
PickSetup setup_pick(std::uint32_t seed, Pick pick, SimulationOptions options);

}  // namespace physical_ai::sim
