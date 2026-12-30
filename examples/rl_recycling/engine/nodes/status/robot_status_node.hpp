#pragma once

#include <array>
#include <cstddef>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/node.hpp"

namespace opencr_srf {
class OpenCrBaseHardware;
}  // namespace opencr_srf
namespace lds03_srf {
class LdsBaseHardware;
}  // namespace lds03_srf

namespace rl_recycling {


// OpenCR/LDS-03의 논리 상태/서비스 노드.
// 센서 데이터는 HardwareManager가 발행하고, 여기서는 arm_status/diagnostics와
// 팔 토크/정지/리셋/부저 서비스를 담당한다.
class RobotStatusNode final : public srf_engine::Node {
 public:
  RobotStatusNode(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, lds03_srf::LdsBaseHardware* lidar);
  ~RobotStatusNode() override { shutdown(); }  // before the members go: a running callback still uses them

  void poll();

 private:
  struct MelodyNote {
    int frequency_hz = 0;
    int duration_ms = 0;
  };

  void publish_arm_status();
  bool play_melody(const std::string& name);
  void melody_tick();

  opencr_srf::OpenCrBaseHardware& opencr_;
  lds03_srf::LdsBaseHardware* lidar_;
  srf_engine::Parameter<bool> arm_torque_on_start_;
  srf_engine::Timer poll_timer_;
  double last_arm_status_ = 0.0;

  std::mutex hold_mutex_;
  srf_engine::msgs::JointState hold_;  // arm/stop 때의 팔 자세
  double hold_until_ = 0.0;            // 이때까지 poll 마다 낸다

  std::mutex melody_mutex_;
  std::vector<MelodyNote> melody_;
  std::size_t melody_index_ = 0;
  double melody_next_ = 0.0;
  bool melody_active_ = false;
  srf_engine::Timer melody_timer_;
  srf_engine::Subscription<srf_engine::msgs::String> play_subscription_;  // buzzer/play (멜로디 이름) — 미션이 단계마다 소리 낸다
};

}  // namespace rl_recycling
