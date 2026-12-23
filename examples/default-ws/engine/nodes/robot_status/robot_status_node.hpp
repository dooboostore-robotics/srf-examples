#pragma once

#include <array>
#include <cstddef>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/node.hpp"
#include "srf_engine/parameter.hpp"
#include "srf_engine/topic.hpp"

namespace opencr_srf {
class OpenCrDevice;
}  // namespace opencr_srf
namespace lds03_srf {
class LdsDevice;
}  // namespace lds03_srf

namespace srf_default_ws {


// OpenCR/LDS-03의 논리 상태/서비스 노드.
// 센서 데이터는 HardwareManager가 발행하고, 여기서는 arm_status/diagnostics와
// 팔 토크/정지/리셋/부저 서비스를 담당한다.
class RobotStatusNode final : public srf_engine::Node {
 public:
  RobotStatusNode(srf_engine::Context& context, opencr_srf::OpenCrDevice& opencr, lds03_srf::LdsDevice* lidar);
  ~RobotStatusNode() override { shutdown(); }  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다

  void poll();

 private:
  struct MelodyNote {
    int frequency_hz = 0;
    int duration_ms = 0;
  };

  void publish_arm_status();
  bool play_melody(const std::string& name);
  void melody_tick();

  opencr_srf::OpenCrDevice& opencr_;
  lds03_srf::LdsDevice* lidar_;
  srf_engine::Parameter<bool> arm_torque_on_start_;
  srf_engine::Timer poll_timer_;
  double last_arm_status_ = 0.0;

  std::mutex melody_mutex_;
  std::vector<MelodyNote> melody_;
  std::size_t melody_index_ = 0;
  double melody_next_ = 0.0;
  bool melody_active_ = false;
  srf_engine::Timer melody_timer_;
};

}  // namespace srf_default_ws
