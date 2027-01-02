#pragma once
// A real OpenCR 1.0 with the firmware of this folder (firmware/chameleon_opencr), over USB serial. The lines are those of turtlebot_opencr with ten motors instead of five:
//   to the board:    A,<10 targets>  AT,0|1                   from the board: M,<10 x (place, speed, A)>,<10 x °C>  F,<10 errors>  S,… (battery)  I,… (IMU)
// It connects again by itself when the cable was out
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include "engine/hardware/leg_board.hpp"

namespace chameleon {

class OpenCrLegBoard final : public LegBoard {
 public:
  OpenCrLegBoard(std::string name, std::array<std::string, 2> legs, std::string port);
  ~OpenCrLegBoard() override { stop(); }

  void start() override;
  void stop() override;
  void connect() override { wanted_.store(true), start(); }
  void disconnect() override { wanted_.store(false); }
  [[nodiscard]] bool is_connected() const override;  // the port is open and the board has spoken in the last 0.3 s

  [[nodiscard]] Motors motors() const override;
  void send(const Targets& targets) override;
  void send_torque(bool enabled) override { write_line(enabled ? "AT,1" : "AT,0"); }
  void beep(int hertz, int milliseconds) override;
  [[nodiscard]] std::optional<srf_engine::msgs::Imu> consume_imu() override;
  [[nodiscard]] double battery() const override;

 private:
  void loop();
  void on_line(const std::string& line);
  void write_line(const std::string& line);
  void close();

  const std::string port_;
  std::atomic<bool> stop_{true}, wanted_{true};
  std::thread thread_;
  std::mutex fd_mutex_;
  int fd_ = -1;
  mutable std::mutex mutex_;  // everything below
  Motors motors_{};
  std::optional<srf_engine::msgs::Imu> imu_;
  double battery_ = std::numeric_limits<double>::quiet_NaN();
  std::optional<std::chrono::steady_clock::time_point> heard_;  // the last M line
};

}  // namespace chameleon
