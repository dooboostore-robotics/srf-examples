#pragma once
// MAVLink 2 의 말 가운데 쓰는 것만 (mavlink.io 의 common.xml): 비행 컨트롤러 (PX4) 와 말하는 표준. 드라이버와 시뮬 비행 컨트롤러가 같이 쓴다
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

#include "srf_drone_swarm/flight.hpp"

namespace swarm::mavlink {
using srf_drone_swarm::Vec3;

struct Kind {
  std::uint32_t id;
  std::uint8_t size, extra;  // 글의 길이, 뜻이 어긋난 글을 거르는 값 (필드 이름 · 종류에서 셈한다: tests/test_mavlink.cpp)
};
inline constexpr Kind HEARTBEAT{0, 9, 50}, SYS_STATUS{1, 31, 124}, GPS_RAW_INT{24, 30, 24}, GLOBAL_POSITION_INT{33, 28, 104}, COMMAND_LONG{76, 33, 152}, COMMAND_ACK{77, 3, 143}, SET_POSITION_TARGET_LOCAL_NED{84, 53, 143};
inline constexpr Kind kKinds[] = {HEARTBEAT, SYS_STATUS, GPS_RAW_INT, GLOBAL_POSITION_INT, COMMAND_LONG, COMMAND_ACK, SET_POSITION_TARGET_LOCAL_NED};

inline constexpr std::uint16_t kSetMode = 176, kArm = 400;   // MAV_CMD_DO_SET_MODE, MAV_CMD_COMPONENT_ARM_DISARM
inline constexpr std::uint8_t kArmed = 128, kCustomMode = 1;  // HEARTBEAT 의 base_mode
inline constexpr std::uint32_t kOffboard = 6U << 16;         // PX4 의 custom_mode: 밖의 컴퓨터가 몬다
inline constexpr std::uint8_t kRtkFloat = 5;                 // GPS_RAW_INT 의 fix_type: 5 부터 떼로 날 만하다

inline void crc_add(std::uint16_t& crc, std::uint8_t byte) {
  std::uint8_t t = byte ^ static_cast<std::uint8_t>(crc & 0xFF);
  t = static_cast<std::uint8_t>(t ^ (t << 4));
  crc = static_cast<std::uint16_t>((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4));
}

struct Message {
  std::uint32_t id = 0;
  std::uint8_t system = 0, component = 0;
  std::array<std::uint8_t, 255> payload{};  // 짧게 온 것은 뒤가 0 이다
  template <class T>
  [[nodiscard]] T get(std::size_t at) const {  // little endian 기계만 (x86 · ARM)
    T out;
    std::memcpy(&out, payload.data() + at, sizeof(T));
    return out;
  }
  template <class T>
  Message& set(std::size_t at, T value) {
    std::memcpy(payload.data() + at, &value, sizeof(T));
    return *this;
  }
};

inline std::vector<std::uint8_t> encode(const Kind& kind, const Message& message, std::uint8_t sequence) {
  std::uint8_t size = kind.size;
  while (size > 1 && message.payload[size - 1] == 0) --size;
  std::vector<std::uint8_t> out{0xFD, size, 0, 0, sequence, message.system, message.component, static_cast<std::uint8_t>(kind.id), static_cast<std::uint8_t>(kind.id >> 8), static_cast<std::uint8_t>(kind.id >> 16)};
  out.insert(out.end(), message.payload.begin(), message.payload.begin() + size);
  std::uint16_t crc = 0xFFFF;
  for (std::size_t i = 1; i < out.size(); ++i) crc_add(crc, out[i]);
  crc_add(crc, kind.extra);
  out.push_back(static_cast<std::uint8_t>(crc)), out.push_back(static_cast<std::uint8_t>(crc >> 8));
  return out;
}

// 받은 바이트에서 아는 글만. 모르는 글 · 깨진 글은 버린다
inline std::vector<Message> decode(const std::uint8_t* data, std::size_t size) {
  std::vector<Message> out;
  for (std::size_t i = 0; i + 12 <= size;) {
    const std::size_t length = data[i + 1], whole = 12 + length + ((data[i + 2] & 1) != 0 ? 13 : 0);  // 13: 서명
    if (data[i] != 0xFD || (data[i + 2] & ~1) != 0 || i + whole > size) { ++i; continue; }
    const std::uint32_t id = data[i + 7] | data[i + 8] << 8 | data[i + 9] << 16;
    const Kind* kind = nullptr;
    for (const auto& one : kKinds) if (one.id == id) kind = &one;
    if (kind == nullptr) { i += whole; continue; }
    std::uint16_t crc = 0xFFFF;
    for (std::size_t k = 1; k < 10 + length; ++k) crc_add(crc, data[i + k]);
    crc_add(crc, kind->extra);
    if (data[i + 10 + length] != (crc & 0xFF) || data[i + 11 + length] != crc >> 8) { ++i; continue; }
    Message message;
    message.id = id, message.system = data[i + 5], message.component = data[i + 6];
    std::memcpy(message.payload.data(), data + i + 10, length);
    out.push_back(message);
    i += whole;
  }
  return out;
}

// 떼가 같이 쓰는 좌표의 원점. 드론마다 같은 값이어야 한다
//   ponytail: 땅을 평평하게 본다. 원점에서 1 km 까지 몇 cm
struct Origin {
  double latitude = 0.0, longitude = 0.0, altitude = 0.0;  // 도, 도, m
  [[nodiscard]] Vec3 to_world(double lat, double lon, double alt) const {
    return {(lon - longitude) * kDegree * std::cos(latitude * M_PI / 180.0), (lat - latitude) * kDegree, alt - altitude};
  }
  [[nodiscard]] Vec3 to_globe(const Vec3& p) const {
    return {latitude + p[1] / kDegree, longitude + p[0] / (kDegree * std::cos(latitude * M_PI / 180.0)), altitude + p[2]};
  }
  static constexpr double kDegree = 6378137.0 * M_PI / 180.0;  // m
};

// UDP 한 짝: 받은 곳을 기억해 그리로 답한다
class Link {
 public:
  Link(const std::string& host, std::uint16_t port, std::uint8_t system, std::uint8_t component);  // port 0 = 아무 데나
  ~Link();
  Link(const Link&) = delete;
  Link& operator=(const Link&) = delete;
  void aim(const std::string& host, std::uint16_t port);
  void send(const Kind& kind, Message message);
  [[nodiscard]] std::vector<Message> receive(int timeout_ms);

 private:
  int fd_ = -1;
  std::uint8_t system_, component_, sequence_ = 0;
  std::uint32_t to_host_ = 0;  // network byte order
  std::uint16_t to_port_ = 0;
};

}  // namespace swarm::mavlink
