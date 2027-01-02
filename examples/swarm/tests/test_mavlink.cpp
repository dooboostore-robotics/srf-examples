// MAVLink: 글을 거르는 값이 표준의 필드에서 셈한 것과 같은가, 오간 글이 그대로인가, 드라이버가 함부로 시동을 걸지 않는가
#include <chrono>
#include <map>
#include <string>
#include <thread>

#include "real/hardware/mavlink/mavlink_flight_hardware.hpp"
#include "test_framework.hpp"

using namespace swarm;
using namespace swarm::mavlink;

namespace {
// mavlink.io/en/guide/serialization.html 의 CRC_EXTRA: 보내는 차례의 필드 (종류 이름), 배열은 길이까지
void check(const Kind& kind, const std::string& name, const std::string& fields) {
  std::uint16_t crc = 0xFFFF;
  std::size_t size = 0;
  for (const char c : name + " ") crc_add(crc, static_cast<std::uint8_t>(c));
  for (const char c : fields) crc_add(crc, static_cast<std::uint8_t>(c));
  const std::map<std::string, std::size_t> sizes{{"uint64_t", 8}, {"uint32_t", 4}, {"int32_t", 4}, {"float", 4}, {"uint16_t", 2}, {"int16_t", 2}, {"uint8_t", 1}, {"int8_t", 1}};
  std::string word;
  for (const char c : fields) {
    if (c != ' ') { word += c; continue; }
    if (const auto one = sizes.find(word); one != sizes.end()) size += one->second;
    word.clear();
  }
  CHECK(((crc & 0xFF) ^ (crc >> 8)) == kind.extra);
  CHECK(size == kind.size);
}
void pause(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
}  // namespace

SRF_TEST(the_messages_are_the_standard_ones) {
  check(HEARTBEAT, "HEARTBEAT", "uint32_t custom_mode uint8_t type uint8_t autopilot uint8_t base_mode uint8_t system_status uint8_t mavlink_version ");
  check(SYS_STATUS, "SYS_STATUS", "uint32_t onboard_control_sensors_present uint32_t onboard_control_sensors_enabled uint32_t onboard_control_sensors_health uint16_t load uint16_t voltage_battery int16_t current_battery uint16_t drop_rate_comm uint16_t errors_comm uint16_t errors_count1 uint16_t errors_count2 uint16_t errors_count3 uint16_t errors_count4 int8_t battery_remaining ");
  check(GPS_RAW_INT, "GPS_RAW_INT", "uint64_t time_usec int32_t lat int32_t lon int32_t alt uint16_t eph uint16_t epv uint16_t vel uint16_t cog uint8_t fix_type uint8_t satellites_visible ");
  check(GLOBAL_POSITION_INT, "GLOBAL_POSITION_INT", "uint32_t time_boot_ms int32_t lat int32_t lon int32_t alt int32_t relative_alt int16_t vx int16_t vy int16_t vz uint16_t hdg ");
  check(COMMAND_LONG, "COMMAND_LONG", "float param1 float param2 float param3 float param4 float param5 float param6 float param7 uint16_t command uint8_t target_system uint8_t target_component uint8_t confirmation ");
  check(COMMAND_ACK, "COMMAND_ACK", "uint16_t command uint8_t result ");
  check(SET_POSITION_TARGET_LOCAL_NED, "SET_POSITION_TARGET_LOCAL_NED", "uint32_t time_boot_ms float x float y float z float vx float vy float vz float afx float afy float afz float yaw float yaw_rate uint16_t type_mask uint8_t target_system uint8_t target_component uint8_t coordinate_frame ");
}

SRF_TEST(a_message_comes_back_the_same_and_a_broken_one_does_not) {
  auto bytes = encode(COMMAND_LONG, Message{}.set(0, 1.5F).set(28, kArm), 7);
  bytes.insert(bytes.begin(), {1, 0xFD, 3});  // 앞의 쓰레기
  const auto back = decode(bytes.data(), bytes.size());
  CHECK(back.size() == 1 && back[0].get<float>(0) == 1.5F && back[0].get<std::uint16_t>(28) == kArm);
  bytes[bytes.size() - 4] ^= 1;
  CHECK(decode(bytes.data(), bytes.size()).empty());
  const Origin origin{37.5, 127.0, 30.0};
  const Vec3 globe = origin.to_globe({12.0, -7.0, 3.0}), p = origin.to_world(globe[0], globe[1], globe[2]);
  CHECK(std::abs(p[0] - 12.0) < 1e-6 && std::abs(p[1] + 7.0) < 1e-6 && std::abs(p[2] - 3.0) < 1e-9);
}

SRF_TEST(the_driver_arms_only_when_it_may_and_does_not_take_back_from_a_person) {
  for (const bool allowed : {false, true}) {
    MavlinkFlightHardware flight({.port = 14999, .allow_flight = allowed});
    flight.start();
    Link autopilot("127.0.0.1", 0, 3, 1);
    autopilot.aim("127.0.0.1", 14999);
    bool armed = false, offboard = false, person = false;
    int commands = 0, targets = 0;
    const auto fly = [&](double climb, int ms) {
      commands = targets = 0;
      for (int i = 0; i < ms / 20; ++i) {
        flight.set_velocity({1.0, 0.0, climb});
        autopilot.send(HEARTBEAT, Message{}.set<std::uint32_t>(0, offboard ? kOffboard : 3U << 16).set<std::uint8_t>(6, armed ? kArmed : 0));
        for (const auto& message : autopilot.receive(1)) {
          if (message.id == SET_POSITION_TARGET_LOCAL_NED.id && message.get<float>(20) == 1.0F) ++targets;  // 동쪽 = NED 의 y
          if (message.id != COMMAND_LONG.id) continue;
          ++commands;
          if (person) continue;
          if (message.get<std::uint16_t>(28) == kSetMode) offboard = true;
          if (message.get<std::uint16_t>(28) == kArm) armed = true;
        }
        pause(18);
      }
    };
    CHECK(!flight.flying());
    CHECK(!flight.position());  // RTK 가 없다: 모른다
    fly(0.2, 400);
    CHECK(targets > 3 && commands == 0);  // 뜨라는 말이 아니다
    fly(1.0, 2600);
    CHECK(armed == allowed && (commands != 0) == allowed && flight.flying() == allowed);
    if (!allowed) continue;
    offboard = false, person = true;  // 사람이 조종기로 가져갔다
    fly(1.0, 200);
    fly(1.0, 1500);
    CHECK(commands == 0);
    armed = false;  // 사람이 시동을 껐다
    fly(0.0, 200);
    CHECK(!flight.flying());
  }
}
