#pragma once
// 시뮬의 사람: 리더의 토크를 끄고, 손으로 팔을 잡고 몸을 밀어 정해진 동작을 한다.
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "simulation.hpp"
#include "srf_engine/topic.hpp"

namespace physical_ai::sim {

using Joints = HandGuidedTurtleBot::Joints;

// 손이 지나는 자리: 앞 자리에서 duration 초 동안 부드럽게 옮겨 간다 (smoothstep). base = 출발 자리에서 본 몸
struct KeyFrame {
  double duration = 1.0;
  Joints arm{};
  srf_engine::msgs::Pose2D base{};
};

class Operator {
 public:
  static constexpr Joints kHome{0.0, -1.05, 0.35, 0.70, 0.010};  // ROBOTIS 의 home

  // push = 몸도 민다 (바퀴 토크를 끄고 enable_base). arm = 팔을 따라가게 한다 (enable_arm)
  // look = script 가 끝나면 한 번 불러 그 뒤에 이을 동작을 받는다 (팔로워가 어디 섰는지 보고 겨누기)
  Operator(Simulation& sim, std::vector<KeyFrame> script, bool arm, bool push, std::function<std::vector<KeyFrame>()> look = {});
  ~Operator();

  void step();  // 시뮬레이션 한 걸음 뒤마다 (시뮬레이션 스레드)
  [[nodiscard]] bool following() const { return stage_ == Stage::Play || stage_ == Stage::Done; }  // 팔로워가 1:1 로 따라오는 중
  [[nodiscard]] bool done() const { return stage_ == Stage::Done; }
  [[nodiscard]] const std::string& error() const { return error_; }
  void let_go();  // 손을 놓는다

 private:
  enum class Stage { Grab, Align, Play, Done };
  Simulation& sim_;
  std::vector<KeyFrame> script_;
  const bool arm_, push_;
  std::function<std::vector<KeyFrame>()> look_;
  Stage stage_ = Stage::Grab;
  double stage_time_ = 0.0;
  Joints grabbed_{};
  srf_engine::msgs::Pose2D base_{};
  std::string state_, error_;
  srf_engine::Subscription<srf_engine::msgs::String> subscription_;
};

// 책상 앞 (팔로워 기준 물체 자리를 안다) 에서 물체 하나를 집어 드는 동작. target = 책상 앞에 선 로봇의 base_footprint 에서 본 물체. 팔이 안 닿으면 std::runtime_error
std::vector<KeyFrame> pick_script(const srf_engine::msgs::Pose2D& target, const srf_engine::msgs::Pose2D& base = {});
// 몸을 미는 동작: 제자리에서 돌고 (turn) 곧게 간다 (distance)
void append_turn(std::vector<KeyFrame>& script, double turn, double seconds);
void append_drive(std::vector<KeyFrame>& script, double distance, double seconds);

}  // namespace physical_ai::sim
