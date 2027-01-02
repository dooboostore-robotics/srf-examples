// The firmware of the OpenCR as it is, on this computer, with the real OpenCrLegBoard at the other end of the line. Not the Arduino compiler and not real motors: those need the board
#include <fcntl.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>

#include <functional>

#include "DynamixelSDK.h"  // before the namespace
#include "IMU.h"
#include "engine/hardware/opencr_leg_board.hpp"
#include "test_framework.hpp"

namespace firmware {
#include "firmware/pak/chameleon_opencr/chameleon_opencr.ino"
}

namespace {

bool wait_for(const std::function<bool()>& done, double seconds = 3.0) {
  for (const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds); std::chrono::steady_clock::now() < end; delay(5))
    if (done()) return true;
  return done();
}

int32_t motor(uint8_t id, int address) {
  const std::lock_guard<std::mutex> lock(fake_motors_mutex);
  return fake_motors.at(id).get(address);
}

}  // namespace

SRF_TEST(the_firmware_moves_ten_motors_and_tells_where_they_are) {
  for (const auto id : firmware::ARM_IDS) fake_motors[id].put(132, 2048 + id), fake_motors[id].table[146] = 31;
  fake_motors[15].put(132, 2704), fake_motors[25].put(132, 2704);  // closed
  const int line = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
  CHECK(line >= 0 && ::grantpt(line) == 0 && ::unlockpt(line) == 0);
  const int keep = ::open(::ptsname(line), O_RDWR | O_NOCTTY);  // the terminal stays while the board is not connected
  termios raw{};
  ::tcgetattr(keep, &raw), ::cfmakeraw(&raw), ::tcsetattr(keep, TCSANOW, &raw);
  Serial.fd = line;
  firmware::setup();
  std::atomic<bool> stop{false};
  std::thread running([&] { while (!stop) firmware::loop(); });

  chameleon::OpenCrLegBoard board("front", {"FL", "FR"}, ::ptsname(line));
  board.start();
  CHECK(wait_for([&] { return board.is_connected() && board.motors()[9].temperature > 0; }));
  const auto at_rest = board.motors();
  CHECK(std::abs(at_rest[0].position - 11 * 2 * M_PI / 4096) < 1e-3 && std::abs(at_rest[8].position - 24 * 2 * M_PI / 4096) < 1e-3);
  CHECK(std::abs(at_rest[4].position + 0.010) < 1e-3);  // closed, as the URDF has it
  CHECK(at_rest[3].temperature == 31 && std::abs(board.battery() - 11.8) < 0.01);
  CHECK(motor(11, 116) == 2048 + 11);                   // torque on without a jump
  const auto imu = board.consume_imu();
  CHECK(imu && std::abs(imu->linear_acceleration.z - 9.81) < 0.05);

  chameleon::LegBoard::Targets targets;
  for (std::size_t i = 0; i < targets.size(); ++i) targets[i] = i % 5 == 4 ? -0.010 : 0.1 * static_cast<double>(i) - 0.5;
  board.send(targets);
  CHECK(wait_for([&] { return std::abs(board.motors()[8].position - targets[8]) < 2e-3; }));
  const auto moved = board.motors();
  for (std::size_t i = 0; i < targets.size(); ++i) CHECK(std::abs(moved[i].position - targets[i]) < 2e-3);

  targets.fill(std::numeric_limits<double>::quiet_NaN()), targets[0] = 0.3;  // an empty field keeps the goal
  board.send(targets);
  CHECK(wait_for([&] { return std::abs(board.motors()[0].position - 0.3) < 2e-3; }));
  CHECK(std::abs(board.motors()[1].position - moved[1].position) < 1e-6);

  board.send_torque(false);
  CHECK(wait_for([] { return (motor(11, 64) & 0xFF) == 0 && (motor(25, 64) & 0xFF) == 0; }));
  { const std::lock_guard<std::mutex> lock(fake_motors_mutex); fake_motors[11].put(132, 2600); }  // moved by hand
  board.send_torque(true);
  CHECK(wait_for([] { return (motor(25, 64) & 0xFF) == 1; }));
  CHECK(motor(11, 116) == 2600);

  { const std::lock_guard<std::mutex> lock(fake_motors_mutex); fake_motors[22].table[70] = 32; }  // overload
  CHECK(wait_for([&] { return board.motors()[6].error == 32; }));
  { const std::lock_guard<std::mutex> lock(fake_motors_mutex); fake_motors[22].table[70] = 0, fake_motors[23].table[64] = 0; }  // the 12 V of one motor was away
  CHECK(wait_for([] { return (motor(23, 64) & 0xFF) == 1; }));
  CHECK(motor(23, 112) == static_cast<int32_t>(firmware::ARM_RECOVER_PROFILE_VELOCITY) || motor(23, 112) == static_cast<int32_t>(firmware::ARM_PROFILE_VELOCITY));

  { const std::lock_guard<std::mutex> lock(fake_motors_mutex); fake_motors[24].powered = false; }
  CHECK(wait_for([&] { return board.motors()[8].error == -1; }));
  board.stop();
  stop = true, running.join();
  ::close(keep), ::close(line);
}
