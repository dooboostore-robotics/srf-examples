#include "engine/hardware/opencr_leg_board.hpp"

#include <poll.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <utility>

#include "opencr_srf/opencr_protocol.hpp"
#include "srf_engine/util/serial.hpp"

namespace chameleon {

using std::chrono::steady_clock;

namespace {

// The firmware says how far a finger is from closed, the URDF has closed at -0.010 m
constexpr double kFingerClosed = -0.010;
double zero_of(std::size_t motor) { return motor % 5 == 4 ? kFingerClosed : 0.0; }

}  // namespace

OpenCrLegBoard::OpenCrLegBoard(std::string name, std::array<std::string, 2> legs, std::string port) : LegBoard(std::move(name), std::move(legs)), port_(std::move(port)) {}

void OpenCrLegBoard::start() {
  if (thread_.joinable()) return;
  stop_.store(false);
  thread_ = std::thread([this] { loop(); });
}

void OpenCrLegBoard::stop() {  // the motors keep their torque and the place where they are: the firmware holds it
  stop_.store(true);
  if (thread_.joinable()) thread_.join();
}

bool OpenCrLegBoard::is_connected() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return heard_ && steady_clock::now() - *heard_ < std::chrono::milliseconds(300);
}

LegBoard::Motors OpenCrLegBoard::motors() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return motors_;
}

double OpenCrLegBoard::battery() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return battery_;
}

std::optional<srf_engine::msgs::Imu> OpenCrLegBoard::consume_imu() {
  const std::lock_guard<std::mutex> lock(mutex_);
  return std::exchange(imu_, std::nullopt);
}

void OpenCrLegBoard::send(const Targets& targets) {
  std::string line = "A";
  char text[32];
  for (std::size_t i = 0; i < targets.size(); ++i) {
    const double target = targets[i] - zero_of(i);
    text[0] = '\0';
    if (std::isfinite(target)) std::snprintf(text, sizeof(text), "%.4f", target);
    line += std::string(",") + text;
  }
  write_line(line);
}

void OpenCrLegBoard::beep(int hertz, int milliseconds) { write_line("B," + std::to_string(hertz) + "," + std::to_string(milliseconds)); }

void OpenCrLegBoard::write_line(const std::string& line) {
  const std::lock_guard<std::mutex> lock(fd_mutex_);
  if (fd_ >= 0) (void)srf_engine::serial::write_line(fd_, line);
}

void OpenCrLegBoard::close() {
  {
    const std::lock_guard<std::mutex> lock(fd_mutex_);
    if (fd_ >= 0) srf_engine::serial::close_serial(std::exchange(fd_, -1));
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  motors_ = {}, heard_.reset(), imu_.reset(), battery_ = std::numeric_limits<double>::quiet_NaN();  // nothing from before the cable was out
}

void OpenCrLegBoard::loop() {
  std::string buffer;
  int fd = -1;  // only this thread opens and closes it
  while (!stop_.load()) {
    if (fd < 0 || !wanted_.load()) {
      if (fd >= 0) close(), fd = -1;
      if (wanted_.load()) fd = srf_engine::serial::open_serial(port_, 115200);
      if (fd < 0) {
        for (int i = 0; i < 10 && !stop_.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
        continue;
      }
      buffer.clear();
      const std::lock_guard<std::mutex> lock(fd_mutex_);
      fd_ = fd;
      std::fprintf(stderr, "[chameleon] OpenCR %s: %s\n", name().c_str(), port_.c_str());
    }
    pollfd ready{fd, POLLIN, 0};
    if (::poll(&ready, 1, 100) <= 0) continue;
    char data[4096];
    const auto count = ::read(fd, data, sizeof(data));
    if (count <= 0) {
      if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
      close(), fd = -1;
      continue;
    }
    buffer.append(data, static_cast<std::size_t>(count));
    for (std::size_t end = 0; (end = buffer.find('\n')) != std::string::npos; buffer.erase(0, end + 1)) {
      auto line = buffer.substr(0, end);
      if (!line.empty() && line.back() == '\r') line.pop_back();
      if (!line.empty()) on_line(line);
    }
    if (buffer.size() > 4096) buffer.clear();
  }
  close();
}

void OpenCrLegBoard::on_line(const std::string& line) {
  const auto parsed = opencr_srf::split_line(line);
  if (!parsed) return;
  const auto& [kind, values] = *parsed;
  const std::lock_guard<std::mutex> lock(mutex_);
  if (kind == "M" && values.size() == 4 * kMotors) {
    for (std::size_t i = 0; i < kMotors; ++i) {
      auto& motor = motors_[i];
      motor.position = values[3 * i] + zero_of(i), motor.velocity = values[3 * i + 1], motor.current = values[3 * i + 2];
      motor.temperature = values[3 * kMotors + i] < 0.0 ? std::numeric_limits<double>::quiet_NaN() : values[3 * kMotors + i];
    }
    heard_ = steady_clock::now();
  } else if (kind == "F" && values.size() == kMotors) {
    for (std::size_t i = 0; i < kMotors; ++i) motors_[i].error = static_cast<int>(values[i]);
  } else if (kind == "S") {
    if (const auto status = opencr_srf::parse_status(values)) battery_ = status->battery_voltage;
  } else if (kind == "I") {
    if (auto imu = opencr_srf::parse_imu(values)) imu_ = std::move(*imu);
  }
}

}  // namespace chameleon
