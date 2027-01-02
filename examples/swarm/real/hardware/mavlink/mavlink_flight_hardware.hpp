#pragma once
// PX4 비행 컨트롤러의 드라이버 (srf_drone_swarm/hardware/flight_base_hardware.hpp). 드론에 실린 컴퓨터에서 UDP 로 말한다 (시리얼이면 mavlink-router 가 잇는다)
//   자리 = GLOBAL_POSITION_INT, RTK 가 잡혔을 때만. 속도 = SET_POSITION_TARGET_LOCAL_NED, 20 Hz
//   시동: allow_flight 이고, 오르라는 말이 있을 때만 스스로 건다. 떠 있는 중에 사람이 조종기로 가져가면 (offboard 가 아니게 되면) 되찾지 않는다
//   이 프로그램이 죽으면 PX4 의 offboard 끊김 대책 (COM_OBL_RC_ACT) 이 맡는다
#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include "srf_drone_swarm/hardware/battery_base_hardware.hpp"
#include "srf_drone_swarm/hardware/flight_base_hardware.hpp"
#include "real/hardware/mavlink/mavlink.hpp"

namespace swarm {
using srf_drone_swarm::FlightBaseHardware;
using srf_drone_swarm::BatteryBaseHardware;
using srf_drone_swarm::Battery;
using srf_drone_swarm::Vec3;

class MavlinkFlightHardware final : public FlightBaseHardware {
 public:
  struct Options {
    std::string host = "127.0.0.1";  // 들을 주소. MAVLink 에는 열쇠가 없다: 밖에 열지 않는다
    std::uint16_t port = 14540;
    mavlink::Origin origin;
    bool allow_flight = false;
    std::function<void(const std::string&)> say = [](const std::string&) {};
  };
  explicit MavlinkFlightHardware(Options options);
  ~MavlinkFlightHardware() override { stop(); }
  void start() override;
  void stop() override;
  void connect() override { start(); }
  void disconnect() override { stop(); }
  [[nodiscard]] bool is_connected() const override;  // 비행 컨트롤러의 소식이 1 초 안에 있다
  [[nodiscard]] std::optional<Vec3> position() const override;
  [[nodiscard]] bool flying() const override;  // 시동이 걸려 있다: 비행 컨트롤러가 마지막으로 한 말
  void set_velocity(const Vec3& velocity) override;
  [[nodiscard]] std::optional<Battery> battery() const;

 private:
  void run();
  void hear(const mavlink::Message& message, double now);
  void command(mavlink::Link& link, std::uint16_t what, float p1, float p2);

  const Options options_;
  std::atomic<bool> running_{false};
  std::thread thread_;
  mutable std::mutex mutex_;
  Vec3 at_{}, asked_{};
  Battery battery_;
  std::uint8_t system_ = 0;                                    // 내 비행 컨트롤러 (0 = 아직)
  double beat_ = -1e9, placed_ = -1e9, powered_ = -1e9, asked_when_ = -1e9, tried_ = -1e9;  // 마지막으로 들은 · 한 때 (단조 시계)
  std::uint8_t fix_ = 0;
  bool armed_ = false, offboard_ = false;
};

// 비행 컨트롤러의 전원 모듈이 잰 배터리
class MavlinkBatteryHardware final : public BatteryBaseHardware {
 public:
  explicit MavlinkBatteryHardware(MavlinkFlightHardware& flight) : flight_(flight) {}
  void start() override {}  // 줄은 비행 컨트롤러의 것이다
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return flight_.is_connected(); }
  [[nodiscard]] std::optional<Battery> battery() const override { return flight_.battery(); }

 private:
  MavlinkFlightHardware& flight_;
};

}  // namespace swarm
