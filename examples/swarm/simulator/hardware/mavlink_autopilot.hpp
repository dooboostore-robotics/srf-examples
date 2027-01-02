#pragma once
// 시뮬 드론의 비행 컨트롤러가 진짜 PX4 처럼 MAVLink 로 말한다: 드론 프로그램 (real/) 을 실물에 올릴 그대로 시험한다 (--autopilots)
//   PX4 의 시뮬레이션과 같은 자리: 드론마다 udp 14540 + i 로 말을 건다. 시동 · offboard 를 거쳐야 뜬다
#include <atomic>
#include <chrono>
#include <thread>

#include "real/hardware/mavlink/mavlink.hpp"
#include "simulator/hardware/simulated_flight_hardware.hpp"

namespace swarm {
using srf_drone_swarm::Vec3;

class MavlinkAutopilot {
 public:
  MavlinkAutopilot(SimulatedFlightHardware& flight, SimulatedBatteryHardware& battery, const mavlink::Origin& origin, std::uint16_t port, std::uint8_t system)
      : flight_(flight), battery_(battery), origin_(origin), link_("127.0.0.1", 0, system, 1), thread_([this, port] { run(port); }) {}
  ~MavlinkAutopilot() { running_ = false, thread_.join(); }

 private:
  static double steady() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
  void run(std::uint16_t port) {
    using namespace mavlink;
    link_.aim("127.0.0.1", port);
    double beat = 0.0, placed = 0.0, heard = 0.0, landed = 0.0;
    bool armed = false, offboard = false;
    Vec3 asked{};
    while (running_) {
      const auto messages = link_.receive(10);
      const double now = steady();
      for (const auto& message : messages) {
        if (message.id == SET_POSITION_TARGET_LOCAL_NED.id) asked = {message.get<float>(20), message.get<float>(16), -message.get<float>(24)}, heard = now;
        if (message.id != COMMAND_LONG.id) continue;
        const auto what = message.get<std::uint16_t>(28);
        const bool ready = now - heard < 0.5;  // PX4 도 속도가 오고 있지 않으면 offboard 를 거절한다
        if (what == kSetMode) offboard = ready;
        if (what == kArm) armed = ready && offboard && message.get<float>(0) == 1.0F, landed = now;
        link_.send(COMMAND_ACK, Message{}.set(0, what).set<std::uint8_t>(2, ready ? 0 : 1));
      }
      if (now - heard > 0.5) asked = {};  // 드론 프로그램이 죽었다: 떠서 기다린다
      if (flight_.flying() || asked[2] > 0.1) landed = now;
      if (now - landed > 2.0) armed = false;  // 내려앉으면 시동을 끈다
      flight_.set_velocity(armed && offboard ? asked : Vec3{});
      if (now - beat >= 0.5) {
        beat = now;
        link_.send(HEARTBEAT, Message{}.set<std::uint32_t>(0, offboard ? kOffboard : 3U << 16).set<std::uint8_t>(4, 2).set<std::uint8_t>(5, 12).set<std::uint8_t>(6, kCustomMode | (armed ? kArmed : 0)).set<std::uint8_t>(7, armed ? 4 : 3).set<std::uint8_t>(8, 3));
        link_.send(GPS_RAW_INT, Message{}.set<std::uint8_t>(28, 6).set<std::uint8_t>(29, 20));
        if (const auto battery = battery_.battery()) link_.send(SYS_STATUS, Message{}.set(14, static_cast<std::uint16_t>(battery->voltage * 1000.0)).set(30, static_cast<std::int8_t>(battery->charge * 100.0)));
      }
      if (now - placed >= 0.02) {
        placed = now;
        if (const auto at = flight_.position()) {
          const Vec3 globe = origin_.to_globe(*at);
          link_.send(GLOBAL_POSITION_INT, Message{}.set(4, static_cast<std::int32_t>(std::llround(globe[0] * 1e7))).set(8, static_cast<std::int32_t>(std::llround(globe[1] * 1e7))).set(12, static_cast<std::int32_t>(std::llround(globe[2] * 1e3))));
        }
      }
    }
  }

  SimulatedFlightHardware& flight_;
  SimulatedBatteryHardware& battery_;
  const mavlink::Origin origin_;
  mavlink::Link link_;
  std::atomic<bool> running_{true};
  std::thread thread_;
};

}  // namespace swarm
