#pragma once
// What the firmware uses of Arduino, of the OpenCR core and of the DynamixelSDK, for a computer: the motors are control tables in memory, the USB serial port is a pseudo terminal
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

inline uint32_t millis() {
  static const auto start = std::chrono::steady_clock::now();
  return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count()) + 1;
}
inline void delay(unsigned long ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
inline void tone(int, unsigned int, unsigned long) {}
inline float getPowerInVoltage() { return 11.8f; }
#define BDPIN_BUZZER 0
#define constrain(value, low, high) ((value) < (low) ? (low) : ((value) > (high) ? (high) : (value)))

struct FakeSerial {
  int fd = -1;  // not blocking
  void begin(long) {}
  int available() {
    if (next_ < got_) return 1;
    next_ = 0, got_ = std::max<ssize_t>(0, ::read(fd, buffer_, sizeof(buffer_)));
    return got_ > 0;
  }
  int read() { return buffer_[next_++]; }
  void print(const char* text) { out_ += text; }
  void print(char one) { out_ += one; }
  template <typename Number>
  void print(Number value, int digits = 2) {
    if constexpr (std::is_integral_v<Number>) out_ += std::to_string(value);
    else if (std::isnan(value)) out_ += "nan";
    else { char text[32]; std::snprintf(text, sizeof(text), "%.*f", digits, static_cast<double>(value)); out_ += text; }
  }
  template <typename Any>
  void println(Any value, int digits = 2) { print(value, digits), println(); }
  void println() {
    out_ += "\r\n";
    (void)!::write(fd, out_.data(), out_.size());
    out_.clear();
  }

 private:
  char buffer_[256];
  ssize_t next_ = 0, got_ = 0;
  std::string out_;
};
inline FakeSerial Serial;

// A Dynamixel: its control table. With torque it is at its goal at once
struct FakeMotor {
  std::array<uint8_t, 148> table{};
  bool powered = true;
  int32_t get(int address) const { int32_t v; std::memcpy(&v, &table[address], 4); return v; }
  void put(int address, int32_t v) { std::memcpy(&table[address], &v, 4); }
};
inline std::map<uint8_t, FakeMotor> fake_motors;
inline std::mutex fake_motors_mutex;

inline constexpr int COMM_SUCCESS = 0;
namespace dynamixel {
struct PortHandler {
  static PortHandler* getPortHandler(const char*) { static PortHandler one; return &one; }
  void openPort() {}
  void setBaudRate(int) {}
};
struct PacketHandler {
  static PacketHandler* getPacketHandler(float) { static PacketHandler one; return &one; }
  int writeTxRx(uint8_t id, uint16_t address, const void* data, int size) {
    const std::lock_guard<std::mutex> lock(fake_motors_mutex);
    const auto motor = fake_motors.find(id);
    if (motor == fake_motors.end() || !motor->second.powered) return -1;
    auto& table = motor->second.table;
    if (address < 64 && table[64] != 0) return COMM_SUCCESS;  // the EEPROM does not change while the torque is on
    std::memcpy(&table[address], data, static_cast<std::size_t>(size));
    if (table[64] != 0) std::memcpy(&table[132], &table[116], 4);
    return COMM_SUCCESS;
  }
  int readTxRx(PortHandler*, uint8_t id, uint16_t address, uint16_t size, uint8_t* data, uint8_t*) {
    const std::lock_guard<std::mutex> lock(fake_motors_mutex);
    const auto motor = fake_motors.find(id);
    if (motor == fake_motors.end() || !motor->second.powered) return -1;
    std::memcpy(data, &motor->second.table[address], size);
    return COMM_SUCCESS;
  }
  int write1ByteTxRx(PortHandler*, uint8_t id, uint16_t a, uint8_t v, uint8_t*) { return writeTxRx(id, a, &v, 1); }
  int write2ByteTxRx(PortHandler*, uint8_t id, uint16_t a, uint16_t v, uint8_t*) { return writeTxRx(id, a, &v, 2); }
  int write4ByteTxRx(PortHandler*, uint8_t id, uint16_t a, uint32_t v, uint8_t*) { return writeTxRx(id, a, &v, 4); }
  int read1ByteTxRx(PortHandler* p, uint8_t id, uint16_t a, uint8_t* v, uint8_t* e) { return readTxRx(p, id, a, 1, v, e); }
  int read4ByteTxRx(PortHandler* p, uint8_t id, uint16_t a, uint32_t* v, uint8_t* e) { return readTxRx(p, id, a, 4, reinterpret_cast<uint8_t*>(v), e); }
  int ping(PortHandler* p, uint8_t id, uint16_t* model, uint8_t* e) { uint8_t v; *model = 1020; return readTxRx(p, id, 0, 1, &v, e); }
  int reboot(PortHandler*, uint8_t id, uint8_t*) {
    const std::lock_guard<std::mutex> lock(fake_motors_mutex);
    auto& table = fake_motors[id].table;
    table[64] = 0, table[70] = 0;
    return COMM_SUCCESS;
  }
};
struct GroupSyncWrite {
  GroupSyncWrite(PortHandler*, PacketHandler* bus, uint16_t address, uint16_t size) : bus_(bus), address_(address), size_(size) {}
  void addParam(uint8_t id, const uint8_t* data) { all_.emplace_back(id, std::vector<uint8_t>(data, data + size_)); }
  void txPacket() { for (const auto& [id, data] : all_) bus_->writeTxRx(id, address_, data.data(), size_); }
  void clearParam() { all_.clear(); }

 private:
  PacketHandler* bus_;
  uint16_t address_, size_;
  std::vector<std::pair<uint8_t, std::vector<uint8_t>>> all_;
};
}  // namespace dynamixel
