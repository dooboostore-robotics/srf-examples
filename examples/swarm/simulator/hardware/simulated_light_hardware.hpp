#pragma once
// 시뮬 LED 모듈 (srf_drone_swarm/hardware/light_base_hardware.hpp): 색마다 8 비트이고, 고장 나면 무엇을 시켜도 꺼져 있다. 화면의 불빛은 이 모듈이 내는 색이다
#include <algorithm>
#include <cmath>
#include <mutex>

#include "srf_drone_swarm/hardware/light_base_hardware.hpp"

namespace swarm {
using srf_drone_swarm::LightBaseHardware;
using srf_drone_swarm::Vec3;

class SimulatedLightHardware final : public LightBaseHardware {
 public:
  explicit SimulatedLightHardware(bool broken = false) : broken_(broken) {}
  void start() override { connect(); }
  void stop() override { disconnect(); }
  void connect() override { set_connected(true); }
  void disconnect() override { set_connected(false); }
  [[nodiscard]] bool is_connected() const override {
    std::lock_guard<std::mutex> lock(mutex_);
    return connected_;
  }
  void set_color(const Vec3& color) override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!connected_ || broken_) return;
    for (int i = 0; i < 3; ++i) color_[i] = std::round(std::clamp(color[i], 0.0, 1.0) * 255.0) / 255.0;
  }
  [[nodiscard]] std::optional<Vec3> color() const override {
    std::lock_guard<std::mutex> lock(mutex_);
    return connected_ ? std::optional(color_) : std::nullopt;
  }

 private:
  void set_connected(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    connected_ = on;
    if (!on) color_ = {};
  }
  const bool broken_;
  mutable std::mutex mutex_;
  bool connected_ = false;
  Vec3 color_{};
};

}  // namespace swarm
