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

namespace srf_recycling_ws {

RobotStatusNode::RobotStatusNode(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, lds03_srf::LdsBaseHardware* lidar)
    : Node(context, "robot_status"), opencr_(opencr), lidar_(lidar),
      arm_torque_on_start_(declare_parameter<bool>("arm_torque_on_start", false, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true})) {  // 켤 때 한 번
  last_arm_status_ = now();
  // 기본은 끔: 보드는 켜질 때 스스로 토크를 켠다. 앱만 다시 켜졌는데 토크가 없으면 E-STOP 이 걸렸던 것일 수 있다 — 사람이 켠다
  if (arm_torque_on_start_.value()) {
    opencr_.set_arm_torque(true);
  }
  create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
      "arm/set_torque", [this](const srf_engine::msgs::SetBoolRequest& request) {
        if (!opencr_.set_arm_torque(request.data)) return srf_engine::msgs::SetBoolResponse{false, opencr_srf::TORQUE_REFUSED};
        return srf_engine::msgs::SetBoolResponse{true, request.data ? "torque on" : "torque off"};
      });
  // 관절별 토크 (사용자 2026-12-10: 토크 먹힌 관절만 따로) — "1,0,,1," = joint1~4 · 그리퍼 (1 켬 · 0 끔 · 빈칸 그대로)
  create_service<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>(
      "arm/set_torque_joints", [this](const srf_engine::msgs::String& request) {
        std::array<int, 5> on{-1, -1, -1, -1, -1};
        std::stringstream stream(request.data);
        std::string field;
        for (std::size_t i = 0; i < on.size() && std::getline(stream, field, ','); ++i) {
          if (field == "1" || field == "0") on[i] = field == "1";
          else if (!field.empty()) return srf_engine::msgs::TriggerResponse{false, "칸마다 1 · 0 · 빈칸 (joint1~4, 그리퍼): " + request.data};
        }
        if (!opencr_.set_arm_torque_joints(on)) return srf_engine::msgs::TriggerResponse{false, opencr_srf::TORQUE_REFUSED};
        return srf_engine::msgs::TriggerResponse{true, "torque " + request.data};
      });
  create_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>(
      "arm/stop", [this](const srf_engine::msgs::TriggerRequest&) {
        publish("trajectory_execution_event", srf_engine::msgs::String{"stop"}, srf_engine::QOS_DEFAULT, srf_engine::net::app_id(this->context().id()));  // 가던 궤적부터 취소한다: 아래의 "지금 자세" 는 한 번뿐이라 궤적이 바로 덮어쓴다. 이 App 에만: 중계를 타고 다른 로봇까지 세우지 않게
        const opencr_srf::ArmStatus arm = opencr_.arm_status();
        if (!arm.present) {
          return srf_engine::msgs::TriggerResponse{false, "arm status 없음"};
        }
        opencr_.write_arm(arm.position);
        // 제어 루프는 마지막 팔 명령을 50 ms 마다 다시 쓴다: 미션 · VLA · arm_servo 가 바로 낸 먼 목표가 남아 있으면 끝까지 갔다. 지금 자세를 mux 의 손 조작 자리 (100) 로 내 그 명령을 바꾸고,
        //   1.5 s 동안 되풀이해 늦게 온 명령을 막는다 (arm_servo 는 목표가 끊긴 뒤에도 0.5 s 넘게 낸다). 그리퍼는 뺀다 — 쥔 자세로 바꾸면 힘이 풀려 놓친다
        srf_engine::msgs::JointState hold;
        hold.name = {"joint1", "joint2", "joint3", "joint4"};
        hold.position.assign(arm.position.begin(), arm.position.begin() + 4);
        {
          std::lock_guard<std::mutex> lock(hold_mutex_);
          hold_ = hold, hold_until_ = now() + 1.5;
        }
        publish("arm_joint_command_teleop", std::move(hold), srf_engine::QOS_COMMAND, srf_engine::net::app_id(this->context().id()));  // 이 App 에만: 옆 로봇이 받으면 이 자세로 팔을 움직인다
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
        if (!opencr_.reboot_arm(mask)) return srf_manipulation::ArmResetResponse{false, "The E-STOP is on: reset it first"};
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
  play_subscription_ = subscribe<srf_engine::msgs::String>("buzzer/play", [this](const srf_engine::msgs::String& m) { (void)play_melody(m.data); });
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
  // 분리수거 미션 단계 소리 (사용자 지시 2026-12-08: 시작·끝·단계마다 귀로 구분) — 짧게 (≤ 0.6 s), 다음 소리가 오면 끊고 바꾼다
  //   시작·성공은 올라가고, 실패·끝은 내려가고, 진행 단계는 음 높이·횟수로 가른다
  } else if (name == "mission_start") {   // 시작: 도-미-솔 올라감
    notes = {{523, 110}, {659, 110}, {784, 160}};
  } else if (name == "mission_search") {  // 탐색: 낮은 삑 한 번
    notes = {{698, 90}};
  } else if (name == "mission_target") {  // 대상 정함 (마커로 고름): 삑삑
    notes = {{988, 70}, {0, 60}, {988, 70}};
  } else if (name == "mission_lockon") {  // lockon (서서 본다): 빠르게 세 번
    notes = {{1319, 50}, {0, 40}, {1319, 50}, {0, 40}, {1319, 50}};
  } else if (name == "mission_pick") {    // 집기 시작 (눈으로 붙었다): 높은 긴 삑
    notes = {{1568, 200}};
  } else if (name == "mission_grab") {    // 쥐었다: 올라가는 두 음
    notes = {{1047, 90}, {1568, 150}};
  } else if (name == "mission_deliver") { // 넣으러 간다: 솔-도 내려감 (짧게)
    notes = {{784, 90}, {523, 130}};
  } else if (name == "mission_dropped") { // 통에 넣었다: 도-미-솔-도
    notes = {{523, 90}, {659, 90}, {784, 90}, {1047, 220}};
  } else if (name == "mission_skip") {    // 못 했다 · 넘긴다: 낮고 긴 음
    notes = {{330, 300}};
  } else if (name == "mission_forget") {  // 마커 자리에 없다 (마커 지움): 라-미 내려감
    notes = {{440, 120}, {330, 180}};
  } else if (name == "mission_home") {    // 처음 자리로: 솔-미-도 내려감
    notes = {{784, 110}, {659, 110}, {523, 160}};
  } else if (name == "mission_done") {    // 다 했다: 도-미-솔-도-미 올라감
    notes = {{523, 100}, {659, 100}, {784, 100}, {1047, 100}, {1319, 300}};
  } else if (name == "mission_fail") {    // 미션 실패·중지로 끝: 솔-도 낮게 두 번
    notes = {{392, 200}, {0, 80}, {262, 400}};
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
  {
    std::lock_guard<std::mutex> lock(hold_mutex_);
    if (now() < hold_until_) publish("arm_joint_command_teleop", hold_, srf_engine::QOS_COMMAND, srf_engine::net::app_id(context().id()));
  }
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


}  // namespace srf_recycling_ws
