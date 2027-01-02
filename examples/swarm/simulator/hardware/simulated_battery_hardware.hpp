#pragma once
// 시뮬 배터리 (srf_drone_swarm/hardware/battery_base_hardware.hpp): 떠 있으면 닳고, 오를 때 더 닳는다. 다 닳으면 모터가 선다 (simulated_flight_hardware.hpp)
//   ponytail: 전압은 남은 양에 곧게 비례한다 (4 셀 14.0 ~ 16.8 V). 실물의 굽은 선은 잰 배터리가 생기면
#include <algorithm>
#include <atomic>

#include "srf_drone_swarm/hardware/battery_base_hardware.hpp"

namespace swarm {
using srf_drone_swarm::BatteryBaseHardware;
using srf_drone_swarm::Battery;

class SimulatedBatteryHardware final : public BatteryBaseHardware {
 public:
  SimulatedBatteryHardware(double minutes, double charge) : minutes_(minutes), charge_(charge) {}  // minutes: 가득 찬 것으로 떠 있을 수 있는 시간
  void start() override { connect(); }
  void stop() override { disconnect(); }
  void connect() override { connected_ = true; }
  void disconnect() override { connected_ = false; }
  [[nodiscard]] bool is_connected() const override { return connected_; }
  [[nodiscard]] std::optional<Battery> battery() const override {
    if (!connected_) return std::nullopt;
    const double charge = charge_;
    return Battery{charge, 14.0 + 2.8 * charge};
  }
  void use(double dt, bool flying, double climb) {  // 시뮬레이션 스레드
    const double load = flying ? 1.0 + 0.2 * std::max(0.0, climb) : 0.02;
    charge_ = std::max(0.0, charge_ - dt * load / (minutes_ * 60.0));
  }
  [[nodiscard]] bool empty() const { return charge_ <= 0.0; }

 private:
  const double minutes_;
  std::atomic<double> charge_;
  std::atomic<bool> connected_{false};
};

}  // namespace swarm
