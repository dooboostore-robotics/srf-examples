#include "real/hardware/mavlink/mavlink_flight_hardware.hpp"

#include <chrono>
#include <utility>

namespace swarm {
using srf_drone_swarm::Battery;
using srf_drone_swarm::Vec3;
using namespace mavlink;

namespace {
double steady() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
constexpr double kClimb = 0.5;  // m/s: 이보다 빨리 오르라고 하면 뜨려는 것이다 (땅 위에서 GPS 가 흔들리는 것과 구별)
}  // namespace

MavlinkFlightHardware::MavlinkFlightHardware(Options options) : options_(std::move(options)) {}

void MavlinkFlightHardware::start() {
  if (running_.exchange(true)) return;
  thread_ = std::thread([this] { run(); });
}

void MavlinkFlightHardware::stop() {
  running_ = false;
  if (thread_.joinable()) thread_.join();
}

bool MavlinkFlightHardware::is_connected() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return running_ && steady() - beat_ < 1.5;
}

std::optional<Vec3> MavlinkFlightHardware::position() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return running_ && steady() - placed_ < 0.5 && fix_ >= kRtkFloat ? std::optional(at_) : std::nullopt;
}

std::optional<Battery> MavlinkFlightHardware::battery() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return running_ && steady() - powered_ < 5.0 ? std::optional(battery_) : std::nullopt;
}

bool MavlinkFlightHardware::flying() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return armed_;
}

void MavlinkFlightHardware::set_velocity(const Vec3& velocity) {
  std::lock_guard<std::mutex> lock(mutex_);
  asked_ = velocity, asked_when_ = steady();
}

void MavlinkFlightHardware::hear(const Message& message, double now) {
  if (message.component != 1) return;  // 비행 컨트롤러만 (짐벌 · 지상국의 말도 같은 줄로 온다)
  if (message.id == HEARTBEAT.id && system_ == 0) system_ = message.system, options_.say("autopilot " + std::to_string(system_));
  if (message.system != system_) return;
  switch (message.id) {
    case HEARTBEAT.id: {
      const std::uint8_t mode = message.get<std::uint8_t>(6);
      const bool armed = (mode & kArmed) != 0, offboard = (message.get<std::uint32_t>(0) & 0x00FF0000U) == kOffboard;
      if (armed != armed_) options_.say(armed ? "armed" : "disarmed");
      if (armed && armed_ && offboard_ && !offboard) options_.say("a person took over");
      beat_ = now, armed_ = armed, offboard_ = offboard;
      break;
    }
    case SYS_STATUS.id: {
      const auto left = message.get<std::int8_t>(30);
      const auto voltage = message.get<std::uint16_t>(14);
      if (left >= 0) battery_ = {left / 100.0, voltage == 0xFFFF ? 0.0 : voltage / 1000.0}, powered_ = now;  // -1 = 재지 못한다
      break;
    }
    case GPS_RAW_INT.id: fix_ = message.get<std::uint8_t>(28); break;
    case GLOBAL_POSITION_INT.id:
      at_ = options_.origin.to_world(message.get<std::int32_t>(4) * 1e-7, message.get<std::int32_t>(8) * 1e-7, message.get<std::int32_t>(12) * 1e-3), placed_ = now;
      break;
    case COMMAND_ACK.id:
      if (const auto result = message.get<std::uint8_t>(2); result != 0) options_.say("command " + std::to_string(message.get<std::uint16_t>(0)) + " refused: " + std::to_string(result));
      break;
    default: break;
  }
}

void MavlinkFlightHardware::command(Link& link, std::uint16_t what, float p1, float p2) {
  link.send(COMMAND_LONG, Message{}.set(0, p1).set(4, p2).set(28, what).set<std::uint8_t>(30, system_).set<std::uint8_t>(31, 1));
}

void MavlinkFlightHardware::run() {
  try {
    Link link(options_.host, options_.port, 255, 191);  // 191 = 실린 컴퓨터
    double beat = 0.0, sent = 0.0;
    while (running_) {
      const auto messages = link.receive(10);
      const double now = steady();
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto& message : messages) hear(message, now);
      if (now - beat >= 1.0) beat = now, link.send(HEARTBEAT, Message{}.set<std::uint8_t>(4, 18).set<std::uint8_t>(5, 8).set<std::uint8_t>(7, 4).set<std::uint8_t>(8, 3));
      if (system_ == 0 || now - sent < 0.05) continue;
      sent = now;
      const Vec3 v = now - asked_when_ < 0.5 ? asked_ : Vec3{};
      Message target;  // NED: 북 · 동 · 아래. 속도와 도는 빠르기 (0) 만 쓴다
      target.set(16, static_cast<float>(v[1])).set(20, static_cast<float>(v[0])).set(24, static_cast<float>(-v[2]));
      target.set<std::uint16_t>(48, 7 | 448 | 1024).set<std::uint8_t>(50, system_).set<std::uint8_t>(51, 1).set<std::uint8_t>(52, 1);
      link.send(SET_POSITION_TARGET_LOCAL_NED, target);
      if (options_.allow_flight && !armed_ && v[2] > kClimb && now - tried_ >= 1.0) {
        tried_ = now;
        if (!offboard_) command(link, kSetMode, kCustomMode, 6.0F);
        else command(link, kArm, 1.0F, 0.0F);
      }
    }
  } catch (const std::exception& error) {
    options_.say(error.what());
    running_ = false;
  }
}

}  // namespace swarm
