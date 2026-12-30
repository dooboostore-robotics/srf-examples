#pragma once
// 아이폰 두 대의 IMU 로 두 팔을 움직인다: 폰을 돌린 만큼 그 팔의 그리퍼가 돈다 (phone_arm.hpp, configs/teleop.yaml)
//   켜는 것은 사람이다: ROS 2 의 상태 (LifecycleNode) 로 activate. 그때부터 끌 때까지 따라간다. 폰은 하나만 있어도, 나중에 붙어도, 끊겼다 와도 된다: 온 때의 폰과 팔이 기준이라 튀지 않는다. 폰이 없는 팔은 서 있다
//   스스로 끄는 때 (deactivate, 두 팔 다 선다): 누가 팔을 세웠다 (E-STOP · 멈추기), 다른 쪽이 팔을 가져갔다, 팔이 없어졌다. 다시 켜는 것도 사람이다
//   구독 <폰>/imu/data · joint_states, 액션 <제어기>/follow_joint_trajectory, 발행 (따라가는 동안) <폰>/target_pose (손끝의 목표) · <폰>/target_joint_states (팔이 가고 있는 자세) · diagnostics
//   파라미터 input_timeout (s) · calibration_delay (s) · period (s) · reach (m) · max_acceleration (rad/s²) · sensitivity (배) · max_speed (rad/s). reach 부터는 움직이는 중에도 바꾼다 (set_parameters)
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "engine/teleop/phone_arm.hpp"
#include "openarm_srf/arms/arm_check.hpp"
#include "openarm_srf/arms/arms_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/lifecycle/lifecycle_node.hpp"
#include "srf_engine/util/json.hpp"

namespace openarm {

class IphoneImuArmTeleopNode final : public srf_engine::LifecycleNode {
 public:
  // teleop: configs/teleop.yaml (arms, 나머지는 파라미터). 팔의 제어기와 같은 App 에 둔다. check 가 이것보다 오래 산다. 설정이 틀렸으면 던진다
  IphoneImuArmTeleopNode(srf_engine::Context& context, const srf_engine::Json& teleop, const openarm_srf::ArmsConfig& arms, const openarm_srf::ArmCheck& check);
  ~IphoneImuArmTeleopNode() override;

 protected:
  CallbackReturn on_activate(const State& previous) override;
  CallbackReturn on_deactivate(const State& previous) override;

 private:
  void step();
  void halt();  // 두 팔을 세운다. mutex_ 를 쥐고 부른다
  void publish_diagnostics();

  srf_engine::Parameter<double> input_timeout_, calibration_delay_, reach_, sensitivity_, max_speed_, max_acceleration_, near_speed_, look_ahead_, push_;
  double fastest_ = 0.0;  // rad/s: max_speed 는 여기까지
  const openarm_srf::ArmCheck& check_;
  const std::string root_frame_;
  std::mutex mutex_;                              // arms_ 의 목표 · way_
  std::vector<std::unique_ptr<PhoneArm>> arms_;
  std::optional<openarm_srf::ArmWalk> way_;                    // 두 팔이 켠 때부터 가는 길. 없으면 꺼져 있다
  std::mutex measured_mutex_;                     // 걸음을 보내는 동안에도 관절 값은 들어온다
  PhoneArm::Positions measured_;
  double measured_at_ = -1e18;
};

}  // namespace openarm
