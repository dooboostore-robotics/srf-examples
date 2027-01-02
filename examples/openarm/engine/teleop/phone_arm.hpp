#pragma once
// 폰 하나 → 팔 하나: 폰을 사람의 아래팔 끝에 달린 것으로 본다. 켠 때부터 폰이 돈 만큼, 손끝이 그 뒤 reach 에 있는 팔꿈치를 중심으로 돈다: 폰의 앞을 들면 손이 올라가고, 왼쪽으로 돌리면 왼쪽으로 간다. 폰이 제자리로 오면 손도 제자리다
//   팔이 목표로 다가가고, 더 못 가면 (못 닿는다 · 막혔다) 목표가 손끝으로 온다. 화면 끝에 닿은 마우스처럼, 폰을 되돌리면 거기서 바로 떠난다
//   켜면 폰마다 어디가 앞인지부터 배운다 (PhoneCalibration): 그때까지 팔은 서 있다. 폰을 옮긴 것은 앞뒤로 짧게 밀고 멈춘 것만 안다 (PhonePush). 관절 값은 srf-manipulation 의 IK (ArmChain::nearest): 위치가 먼저이고 방향은 되는 만큼
//   폰이 아직 없거나, 끊기거나, 방향이 튀거나, 150° 넘게 돌리면 팔은 서 있고, 그다음부터는 그때의 폰과 팔을 새 기준으로 이어 간다: 그 사이에 폰을 돌린 것은 팔에 가지 않는다
//   몸이나 다른 팔에 닿을 자리면 (ArmWalk) 그 직전까지 가서 서 있고, 갈 수 있는 쪽으로 폰을 돌리면 다시 따라간다
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "engine/teleop/phone_turn.hpp"
#include "openarm_srf/arms/arm_goals.hpp"
#include "openarm_srf/arms/arm_walk.hpp"
#include "openarm_srf/arms/arms_config.hpp"
#include "openarm_srf/hardware/openarm_base_hardware.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_manipulation/arm_chain.hpp"
#include "srf_manipulation/nodes/arm_servo_node.hpp"

namespace openarm {

// 따라가는 방식. 노드의 파라미터에서 온다
struct Following {
  double reach = 0.5;             // m: 팔꿈치에서 손끝까지
  double sensitivity = 1.0;       // 폰을 돌린 각도의 몇 배로 손이 도나
  double max_speed = 0.8;         // rad/s
  double max_acceleration = 3.0;  // rad/s²: 부드럽게 떠나고 선다
  double near_speed = 0.4;        // rad/s: 몸이나 다른 팔이 앞에 있을 때. 빠르면 팔이 스스로 E-STOP 을 건다 (ArmCheck::guard 는 0.05 s 앞을 본다)
  double push = 1.0;              // 폰을 앞뒤로 짧게 민 거리의 몇 배로 손이 가나. 0: 안 간다
  double look_ahead = 0.12;       // s: 멈추는 거리에 더해 이만큼 앞까지 본다
};

class PhoneArm {
 public:
  using Positions = std::map<std::string, double>;  // 관절 → rad

  // own: configs/teleop.yaml 의 arms 하나. limits: 팔의 관절 전부. 설정이 틀렸으면 std::runtime_error
  PhoneArm(srf_engine::Context& context, std::string phone, const srf_engine::Json& own, const openarm_srf::ArmsConfig& arms, const srf_engine::UrdfRobot& robot, const std::vector<openarm_srf::Joint>& limits);

  void take(const srf_engine::msgs::Imu& imu, double now) { turn_.take(imu, now); }
  [[nodiscard]] const PhoneTurn& turn() const { return turn_; }
  [[nodiscard]] const std::string& phone() const { return phone_; }
  [[nodiscard]] const std::string& blocked() const { return blocked_; }  // 무엇에 닿을까 봐 서 있나. 빈 글: 따라가는 중

  [[nodiscard]] bool slow() const { return slow_; }  // 몸이나 다른 팔이 가까워 천천히 가는 중

  [[nodiscard]] const srf_engine::msgs::Transform& goal() const { return goal_; }  // 폰이 가리키는 손끝의 자리와 방향
  // 화면의 미리보기: 팔이 가고 있는 자세 (joints() 차례), 거기 못 가는 까닭 (빈 글: 간다)
  [[nodiscard]] const std::vector<std::string>& joints() const { return goals_.joints(); }
  [[nodiscard]] const srf_manipulation::Joints& target() const { return target_; }
  [[nodiscard]] const std::string& unreachable() const { return unreachable_; }
  [[nodiscard]] bool waiting() const { return absent_; }                       // 폰을 기다리며 서 있나

  // 팔이 지금 있는 자리에서 시작한다. 폰은 아직 없어도 된다. delay: s, 앞을 배우기 전에 폰을 쥘 시간. 아무것도 보내지 않는다. 빈 글, 또는 못 하는 까닭
  [[nodiscard]] std::string start(const Positions& measured, double now, double delay);
  // 한 걸음. way: 두 팔이 같이 쓰는, 켠 때부터의 길. 빈 글, 또는 그만둘 까닭
  [[nodiscard]] std::string step(const Positions& measured, double now, double timeout, const Following& how, openarm_srf::ArmWalk& way);
  void stop() { goals_.cancel(); }

 private:
  [[nodiscard]] srf_engine::msgs::Quaternion turned(double sensitivity) const;  // 손이 돌 만큼: 폰이 돈 것의 몇 배
  [[nodiscard]] std::string say(const std::string& why) const { return why.empty() ? why : phone_ + ": " + why; }

  const std::string phone_;
  PhoneTurn turn_;
  openarm_srf::ArmGoals goals_;
  srf_manipulation::ArmChain chain_;        // 한계는 켤 때 정한다
  std::vector<openarm_srf::Joint> limits_;  // goals_.joints() 차례
  std::vector<srf_manipulation::ServoAxis> sent_;  // 폰이 가리키는 자세로 부드럽게 가는 중: 마지막에 보낸 자리와 빠르기
  srf_manipulation::Joints home_;           // 켠 때의 자세. 손이 같은 자리여도 팔꿈치는 여러 자리일 수 있다: 이쪽으로 당긴다
  std::vector<double> before_;              // 그 앞 걸음의 자리: 마지막 것이 거절되면 여기로 돌아온다
  double sent_at_ = 0.0, moving_at_ = 0.0;  // s: 마지막 걸음을 보낸 때, 팔이 마지막으로 가고 있던 때
  srf_engine::msgs::Transform begin_, goal_;  // 기준일 때의 손끝, 지금의 목표
  srf_manipulation::Joints target_;
  srf_engine::msgs::Transform edge_;  // unreachable_ 인 동안: 갈 수 있는 끝. 목표는 이것을 넘지 않는다
  std::deque<std::pair<double, std::vector<double>>> trail_;  // 방금 지나온 자리 (때, 관절), 오래된 것부터: 거절되면 여기로 물러난다
  std::string blocked_, unreachable_;
  bool slow_ = false;
  bool absent_ = true, standing_ = true;  // 폰이 없다. 없거나 앞을 아직 몰라 서 있다
};

}  // namespace openarm
