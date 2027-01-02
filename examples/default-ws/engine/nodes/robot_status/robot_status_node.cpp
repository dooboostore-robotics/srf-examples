#include "robot_status_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <utility>
#include <vector>

#include "lds03_srf/hardware/lds_base_hardware.hpp"
#include "opencr_srf/buzzer.hpp"
#include "opencr_srf/hardware/opencr_base_hardware.hpp"
#include "srf_engine/util/strings.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"
#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/msgs.hpp"

namespace srf_default_ws {

RobotStatusNode::RobotStatusNode(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, lds03_srf::LdsBaseHardware* lidar)
    : Node(context, "robot_status"), opencr_(opencr), lidar_(lidar),
      arm_torque_on_start_(declare_parameter<bool>("arm_torque_on_start", true, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})) {  // 켤 때 한 번
  last_arm_status_ = now();
  // 부팅 직후 토크가 꺼져 있으면 팔이 중력으로 떨어진다. 기본은 현재 자세를 잡게 한다.
  if (arm_torque_on_start_.value()) {
    opencr_.set_arm_torque(true);
  }
  create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
      "arm/set_torque", [this](const srf_engine::msgs::SetBoolRequest& request) {
        opencr_.set_arm_torque(request.data);
        return srf_engine::msgs::SetBoolResponse{true, request.data ? "torque on" : "torque off"};
      });
  create_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>(
      "arm/stop", [this](const srf_engine::msgs::TriggerRequest&) {
        const opencr_srf::ArmStatus arm = opencr_.arm_status();
        if (!arm.present) {
          return srf_engine::msgs::TriggerResponse{false, "arm status 없음"};
        }
        opencr_.write_arm(arm.position);
        return srf_engine::msgs::TriggerResponse{true, "현재 자세 유지"};
      });
  // buzzer · arm/reset 를 다른 프로세스(뷰어 · data-maker)가 부를 수 있게 codec 등록
  opencr_srf::register_buzzer_codecs();
  srf_manipulation::register_codecs();
  create_service<opencr_srf::BuzzerRequest, opencr_srf::BuzzerResponse>(
      "buzzer", [this](const opencr_srf::BuzzerRequest& request) {
        if (request.frequency <= 0 || request.duration <= 0) {
          return opencr_srf::BuzzerResponse{false, "frequency/duration은 0보다 커야 한다"};
        }
        {
          std::lock_guard<std::mutex> lock(melody_mutex_);
          melody_active_ = false;
        }
        opencr_.buzzer(request.frequency, request.duration);
        return opencr_srf::BuzzerResponse{true, "buzzer"};
      });
  create_service<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>(
      "buzzer/melody", [this](const srf_engine::msgs::String& request) {
        if (!play_melody(request.data)) {
          return srf_engine::msgs::TriggerResponse{
              false, "melody: mario_death|success|party|alarm|beep"};
        }
        return srf_engine::msgs::TriggerResponse{true, "melody " + request.data};
      });
  create_service<srf_manipulation::ArmResetRequest, srf_manipulation::ArmResetResponse>(
      "arm/reset", [this](const srf_manipulation::ArmResetRequest& request) {
        std::array<bool, 5> mask{};
        const std::string text = request.target;
        if (text.empty() || text == "all" || text == "*") {
          mask.fill(true);
        } else {
          std::stringstream stream(text);
          std::string token;
          while (std::getline(stream, token, ',')) {
            const std::size_t begin = token.find_first_not_of(" \t");
            const std::size_t end = token.find_last_not_of(" \t");
            if (begin == std::string::npos) {
              continue;
            }
            token = token.substr(begin, end - begin + 1);
            if (token == "all" || token == "*") {
              mask.fill(true);
            } else if (token == "joint1" || token == "1" || token == "11") {
              mask[0] = true;
            } else if (token == "joint2" || token == "2" || token == "12") {
              mask[1] = true;
            } else if (token == "joint3" || token == "3" || token == "13") {
              mask[2] = true;
            } else if (token == "joint4" || token == "4" || token == "14") {
              mask[3] = true;
            } else if (token == "gripper" || token == "grip" || token == "5" || token == "15") {
              mask[4] = true;
            }
          }
        }
        opencr_.reboot_arm(mask);
        logger().info("팔 리셋(AR): j1=%d j2=%d j3=%d j4=%d grip=%d", mask[0], mask[1], mask[2],
                      mask[3], mask[4]);
        return srf_manipulation::ArmResetResponse{true, "arm reset"};
      });
  logger().info("로봇 %s: OpenCR=%s, LDS-03=%s", "turtlebot3_waffle_pi",
                opencr_.port().c_str(), (lidar_ != nullptr) ? lidar_->port().c_str() : "없음");
  logger().info("OpenCR IMU는 켠 뒤 2초 동안 가만히 둬야 자이로 편향을 잡는다");
  // main loop와 무관하게 진단/arm_status를 주기적으로 발행한다.
  poll_timer_ = create_timer(0.1, [this] { poll(); });
  melody_timer_ = create_timer(0.02, [this] { melody_tick(); });
}

bool RobotStatusNode::play_melody(const std::string& name) {
  std::vector<MelodyNote> notes;
  if (name == "mario_death") {
    // Super Mario Bros. death jingle (RTTTL smbdeath, tempo 90)
    notes = {
        {1047, 80}, {1047, 80}, {1047, 80}, {0, 320},  {988, 160}, {1397, 160},
        {0, 160},   {1397, 160}, {1397, 240}, {1319, 240}, {1175, 160}, {1047, 160},
        {0, 160},   {659, 160},  {0, 160},   {523, 160},
    };
  } else if (name == "success") {
    notes = {{523, 100}, {659, 100}, {784, 100}, {1047, 200}};
  } else if (name == "party") {
    // 쇼/파티용 8초 멜로디. 도-미-솔-도 상승을 두 번, 마지막에 롱톤.
    notes = {
        {523, 120}, {659, 120}, {784, 120}, {1047, 180}, {0, 60},
        {784, 120}, {1047, 120}, {1319, 180}, {0, 60},
        {1047, 120}, {1319, 120}, {1568, 240}, {0, 80},
        {1319, 120}, {1568, 120}, {2093, 300},
    };
  } else if (name == "alarm") {
    notes = {{880, 180}, {0, 80}, {880, 180}, {0, 80}, {880, 180}};
  } else if (name == "beep") {
    notes = {{2000, 150}};
  } else {
    return false;
  }
  std::lock_guard<std::mutex> lock(melody_mutex_);
  melody_ = std::move(notes);
  melody_index_ = 0;
  melody_next_ = now();
  melody_active_ = true;
  return true;
}

void RobotStatusNode::melody_tick() {
  std::lock_guard<std::mutex> lock(melody_mutex_);
  if (!melody_active_) {
    return;
  }
  const double current = now();
  if (current < melody_next_) {
    return;
  }
  if (melody_index_ >= melody_.size()) {
    melody_active_ = false;
    return;
  }
  const MelodyNote note = melody_[melody_index_++];
  if (note.frequency_hz > 0) {
    opencr_.buzzer(note.frequency_hz, note.duration_ms);
  }
  melody_next_ = current + static_cast<double>(note.duration_ms) / 1000.0 + 0.02;
}

void RobotStatusNode::poll() {
  const double current = now();
  if (current - last_arm_status_ >= 0.5) {
    publish_arm_status();
    last_arm_status_ = current;
  }
}

void RobotStatusNode::publish_arm_status() {
  const opencr_srf::ArmStatus arm = opencr_.arm_status();
  std::string text = "present=";
  text += arm.present ? "1" : "0";
  text += ";err=";
  for (std::size_t i = 0; i < arm.error.size(); ++i) {
    if (i != 0) {
      text += ",";
    }
    if (arm.error[i] < 0) {
      text += "x";
    } else {
      text += std::to_string(arm.error[i]);
    }
  }
  text += ";temp=";
  for (std::size_t i = 0; i < arm.temperature.size(); ++i) {
    if (i != 0) {
      text += ",";
    }
    if (!std::isfinite(arm.temperature[i])) {
      text += "x";
    } else {
      text += std::to_string(static_cast<int>(std::lround(arm.temperature[i])));
    }
  }
  text += ";pos=";
  for (std::size_t i = 0; i < arm.position.size(); ++i) {
    if (i != 0) {
      text += ",";
    }
    char buffer[24];
    if (!std::isfinite(arm.position[i])) {
      text += "x";
    } else {
      std::snprintf(buffer, sizeof(buffer), "%.3f", arm.position[i]);
      text += buffer;
    }
  }
  text += ";cur=";
  for (std::size_t i = 0; i < arm.current.size(); ++i) {
    if (i != 0) {
      text += ",";
    }
    char buffer[24];
    if (!std::isfinite(arm.current[i])) {
      text += "x";
    } else {
      std::snprintf(buffer, sizeof(buffer), "%.2f", arm.current[i]);
      text += buffer;
    }
  }
  publish("arm_status", srf_engine::msgs::String{text}, srf_engine::QOS_DEFAULT);
}


}  // namespace srf_default_ws
