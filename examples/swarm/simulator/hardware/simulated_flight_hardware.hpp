#pragma once
// 시뮬 드론의 비행 컨트롤러 (srf_drone_swarm/hardware/flight_base_hardware.hpp). 참값을 주지 않는다: 자리는 GPS 의 오차가 섞인 것이고, 시킨 속도에 바람이 섞인다
#include <atomic>
#include <cmath>
#include <mutex>

#include "srf_drone_swarm/hardware/flight_base_hardware.hpp"
#include "simulator/hardware/simulated_battery_hardware.hpp"
#include "srf_engine/util/random.hpp"
#include "srf_simulator/robots/flying_robot.hpp"

namespace swarm {
using srf_drone_swarm::FlightBaseHardware;
using srf_drone_swarm::Vec3;

struct Outdoors {                                 // configs/simulator_devices.yaml
  double gps_drift = 0.0, gps_drift_time = 30.0;  // m (σ), s: 천천히 흐르는 오차. 높이는 1.5 배
  double gps_noise = 0.0;                         // m (σ): 잴 때마다
  double gust = 0.0, gust_time = 2.0;             // m/s (σ), s: 비행 컨트롤러가 바람을 버티고도 밀리는 빠르기. 드론마다 따로 분다 (같이 밀리는 것보다 나쁜 경우)
};

class SimulatedFlightHardware final : public FlightBaseHardware {
 public:
  SimulatedFlightHardware(srf_simulator::robots::FlyingRobot& body, SimulatedBatteryHardware& battery, const Outdoors& outdoors, unsigned seed) : body_(body), battery_(battery), outdoors_(outdoors), random_(seed), ground_(body.robot().fly->altitude) {
    for (double& d : drift_) d = random_.normal(0.0, outdoors_.gps_drift);
    body.set_odom_callback([this](const srf_engine::msgs::Odometry& odom) { step(odom.header.stamp); });  // 시뮬레이션 스레드, 0.02 초마다
  }
  void start() override { connect(); }
  void stop() override { disconnect(); }
  void connect() override { connected_ = true; }
  void disconnect() override { connected_ = false; }
  [[nodiscard]] bool is_connected() const override { return connected_; }
  [[nodiscard]] std::optional<Vec3> position() const override {
    std::lock_guard<std::mutex> lock(mutex_);
    return connected_ ? at_ : std::nullopt;
  }
  void set_velocity(const Vec3& v) override {
    std::lock_guard<std::mutex> lock(mutex_);
    asked_ = v;
  }
  [[nodiscard]] Vec3 velocity() const {  // 실제 속도
    std::lock_guard<std::mutex> lock(mutex_);
    return moved_;
  }
  [[nodiscard]] bool flying() const override { return flying_; }

 private:
  void step(double time) {
    const double dt = last_ > 0.0 ? time - last_ : 0.0;
    last_ = time;
    const auto wander = [&](Vec3& value, double sigma, double tau) {  // 평균으로 돌아오는 흔들림
      const double keep = std::exp(-dt / tau), kick = sigma * std::sqrt(1.0 - keep * keep);
      for (double& x : value) x = keep * x + random_.normal(0.0, kick);
    };
    wander(drift_, outdoors_.gps_drift, outdoors_.gps_drift_time);
    wander(gust_, outdoors_.gust, outdoors_.gust_time);
    const auto noise = [&] { return random_.normal(0.0, outdoors_.gps_noise); };
    const Vec3 truth{body_.pose.x, body_.pose.y, body_.z};
    std::lock_guard<std::mutex> lock(mutex_);
    at_ = Vec3{truth[0] + drift_[0] + noise(), truth[1] + drift_[1] + noise(), truth[2] + 1.5 * (drift_[2] + noise())};
    if (dt > 0.0) for (int i = 0; i < 3; ++i) moved_[i] = (truth[i] - truth_[i]) / dt;
    truth_ = truth;
    const bool power = connected_ && !battery_.empty();
    flying_ = power && (truth[2] > ground_ + 0.05 || asked_[2] > 0.1);
    battery_.use(dt, flying_, moved_[2]);
    Vec3 v{};
    if (flying_) for (int i = 0; i < 3; ++i) v[i] = asked_[i] + (i == 2 ? 0.5 : 1.0) * gust_[i];
    else if (truth[2] > ground_) v[2] = -5.0;  // 모터가 섰다: 떨어진다 (빠르기는 fly.climb_speed 까지)
    if (truth[2] + v[2] * 0.1 < ground_) v[2] = std::max(v[2], (ground_ - truth[2]) / 0.1);  // 땅
    const double yaw = body_.pose.theta;
    srf_engine::msgs::Twist twist;
    twist.linear = {std::cos(yaw) * v[0] + std::sin(yaw) * v[1], -std::sin(yaw) * v[0] + std::cos(yaw) * v[1], v[2]};
    body_.set_command(twist);
  }

  srf_simulator::robots::FlyingRobot& body_;
  SimulatedBatteryHardware& battery_;
  const Outdoors outdoors_;
  srf_engine::Random random_;
  const double ground_;  // m: 다리로 섰을 때의 높이
  double last_ = 0.0;
  Vec3 drift_{}, gust_{};
  mutable std::mutex mutex_;
  std::optional<Vec3> at_;
  Vec3 asked_{}, truth_{}, moved_{};
  std::atomic<bool> connected_{false}, flying_{false};
};

}  // namespace swarm
