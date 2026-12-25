#pragma once
// 물리값 (robot_physics.hpp) 을 넣은 터틀봇 + 팔. 물리값을 안 주면 (set_physics 를 안 부르면) srf-simulator 의 로봇 그대로다.
//   몸의 물리 (무게 · 바퀴 · 마찰 · 게인) 는 MuJoCo 명세에, 나머지 (속도 비율 · 영점 · 늦음 · 레지스터 칸) 는 모터 보드가 보는 자리 (mounts) 에 넣는다
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "robot/robot_physics.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_simulator/robots/arm_robot.hpp"

namespace physical_ai::sim {

class VariedTurtleBot : public srf_simulator::robots::ArmRobot {
 public:
  using Base = srf_simulator::robots::ArmRobot;
  VariedTurtleBot(bool noisy, std::optional<std::uint32_t> seed, std::string urdf_path, const std::string& srdf_path) : Base(turtlebot(srdf_path), std::move(urdf_path), noisy, seed) {}

  // srf-simulator 가 주는 turtlebot3_manipulation 의 값 (바퀴 · 모터 · 그리퍼) 에 이 로봇의 SRDF
  static srf_simulator::RobotConfig turtlebot(const std::string& srdf_path) {
    auto config = srf_simulator::RobotConfig::load("package://srf_simulator/robots/turtlebot3_manipulation_robot.yaml", srf_simulator::with_simulator_package({}));
    config.arm->srdf = srdf_path;
    return config;
  }

  // 월드가 처음 걷기 전에. registers = 모터 레지스터의 칸 (각 4096 · 속도 0.229 rpm · 전류 2.69 mA) 으로 잘라 읽는다
  void set_physics(const RobotPhysics& physics, bool registers, const Unmodeled& unmodeled = {});

  void tick(double time, double dt) override;
  void sync(const srf_simulator::Physics& physics) override;
  void set_command(const srf_engine::msgs::Twist& command) override;
  void set_wheel_torque(bool enabled) override;
  void set_arm_command(const std::vector<double>& target) override;
  void set_arm_torque(bool enabled) override;
  [[nodiscard]] srf_simulator::mounts::ArmState arm_state() const override;
  [[nodiscard]] double left_position() const override { return physics_ ? wheel(0) : Base::left_position(); }
  [[nodiscard]] double right_position() const override { return physics_ ? wheel(1) : Base::right_position(); }
  [[nodiscard]] double left_velocity() const override { return physics_ ? wheel(2) : Base::left_velocity(); }
  [[nodiscard]] double right_velocity() const override { return physics_ ? wheel(3) : Base::right_velocity(); }

 protected:
  void prepare_body(mjSpec* robot) override;
  void add_motors(mjSpec* world) override;
  void tick_parts(srf_simulator::Physics* physics, double time, double dt) override;

 private:
  struct Sample {
    double time = 0.0;
    std::array<double, 4> wheels{};  // 왼 · 오른 각, 왼 · 오른 속도
    srf_simulator::mounts::ArmState arm;
  };
  void later(std::function<void()> command);
  [[nodiscard]] double wheel(std::size_t i) const;
  // status_delay 앞의 두 표본과 그 사이 몫 (mutex_ 잡은 채로). 아직 없으면 nullopt
  [[nodiscard]] std::optional<std::pair<const Sample*, const Sample*>> delayed(double& mix) const;

  std::optional<RobotPhysics> physics_;
  Unmodeled unmodeled_;
  bool registers_ = false;
  mutable std::mutex mutex_;
  double now_ = 0.0;
  std::deque<std::pair<double, std::function<void()>>> commands_;  // (닿는 시각, 명령)
  std::deque<Sample> samples_;
};

}  // namespace physical_ai::sim
