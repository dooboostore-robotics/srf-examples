// chameleon_opencr — one OpenCR 1.0 with two OpenMANIPULATOR-X as legs. Both boards of the chameleon get this same firmware.
// Made from turtlebot_opencr (templates/my-app): without the wheels, with ten arm motors instead of five.
//
// DYNAMIXEL XM430-W350, 1 Mbps, Protocol 2.0. Pairs with engine/hardware/opencr_leg_board.cpp over USB CDC serial.
//
// Protocol (ASCII lines, '\n' terminated, SI units). Order of the motors: ARM_IDS in arm_config.h
//   SBC -> OpenCR : A,<10 x rad, gripper m>    goal of each motor (empty field = keep)
//   SBC -> OpenCR : AT,0 | AT,1                torque of all off / on. On: each motor stays where it is until the next A
//   SBC -> OpenCR : AR | AR,<10 fields 0/1>    reboot the motors (clears Hardware Error), then torque on again, slowly back to the goal
//   SBC -> OpenCR : B | B,<Hz>,<ms>            buzzer
//   OpenCR -> SBC : M,<10 x (rad|m, rad/s|m/s, A)>,<10 temperatures C>   at STATUS_HZ (nan = never read, temperature -1 = unknown)
//   OpenCR -> SBC : S,0,0,0,0,<uptime ms>,0,0,0,0,<battery V>            at STATUS_HZ (the fields of turtlebot_opencr; no wheels here)
//   OpenCR -> SBC : I,<gyro x,y,z rad/s>,<acceleration x,y,z m/s2>,<quaternion w,x,y,z>   at STATUS_HZ. Keep the chameleon still for 2 s after power on
//   OpenCR -> SBC : F,<10 hardware errors>     on change, every second while one is not 0, else every 5 s
//                   bits: 1 input voltage, 4 overheating, 8 encoder, 16 electrical shock, 32 overload; 0 ok, -1 no answer
//   OpenCR -> SBC : D,<id>:<model | x>,...     who answers, every 5 s while a joint is missing
//
// Safety: when no A comes any more the motors go on to their last goal, which is a fraction of a step away, and hold it. The torque stays on: without it the chameleon falls.
#include <DynamixelSDK.h>
#include <IMU.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "arm_config.h"

#define DXL_BUS_NAME    "3"          // OpenCR Serial3 = DYNAMIXEL bus
#define DXL_BAUD        1000000
#define DXL_PROTOCOL    2.0f

#define ADDR_OPERATING_MODE    11
#define ADDR_TORQUE_ENABLE     64
#define ADDR_HW_ERROR_STATUS   70
#define ADDR_PRESENT_CURRENT   126  // then velocity 128 and position 132: 10 bytes in a row
#define ADDR_PRESENT_POSITION  132
#define ADDR_PRESENT_TEMP      146

#define STATUS_HZ        50                // reading ten motors takes about 5 ms
#define GYRO_FACTOR      0.0010642f        // ADC -> rad/s  (+-2000 deg/s, TurtleBot3 turtlebot3_sensor.h)
#define ACCEL_FACTOR     0.000598550415f   // ADC -> m/s^2  (+-2 g)
#define ERR_REPEAT_MS    1000
#define ERR_REFRESH_MS   5000
#define REBOOT_WAIT_MS   1000

struct __attribute__((packed)) Present { int16_t current; int32_t velocity; int32_t position; };

struct Motor {
  bool set_up, torque, seen;   // torque: what is wanted
  int32_t goal;
  Present present;
  int16_t error, told_error, temperature;
  uint32_t recover_since;      // 0: not on its way back after its torque was lost
};

dynamixel::PortHandler *port;
dynamixel::PacketHandler *bus;
dynamixel::GroupSyncWrite *goals;
cIMU imu;
Motor motors[ARM_N];
bool errors_told = false;
uint32_t status_ms = 0, check_ms = 0, search_ms = 0, error_ms = 0;

static const float TICKS_PER_RAD = 4096.0f / (2.0f * 3.14159265f);
static const float RAD_S_PER_UNIT = 0.229f * 2.0f * 3.14159265f / 60.0f;
static const float A_PER_UNIT = 0.00269f;

static float rad_to_ticks(float rad, float dir) { return 2048.0f + dir * rad * TICKS_PER_RAD; }
static float ticks_to_rad(int32_t ticks, float dir) { return dir * (ticks - 2048) / TICKS_PER_RAD; }

// Piecewise linear over a monotonic table (outside the table = end value)
static float interp(float x, const float *xs, const float *ys, size_t n) {
  const bool up = xs[n - 1] > xs[0];
  if (up ? x <= xs[0] : x >= xs[0]) return ys[0];
  for (size_t i = 1; i < n; ++i)
    if (up ? x <= xs[i] : x >= xs[i]) return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
  return ys[n - 1];
}
static float finger_to_rad(float m) { return interp(m, GRIPPER_FINGER_M, GRIPPER_SERVO_RAD, GRIPPER_TABLE); }
static float rad_to_finger(float r) { return interp(r, GRIPPER_SERVO_RAD, GRIPPER_FINGER_M, GRIPPER_TABLE); }

static bool write1(size_t i, uint16_t address, uint8_t value) { uint8_t e = 0; return bus->write1ByteTxRx(port, ARM_IDS[i], address, value, &e) == COMM_SUCCESS; }
static bool write2(size_t i, uint16_t address, uint16_t value) { uint8_t e = 0; return bus->write2ByteTxRx(port, ARM_IDS[i], address, value, &e) == COMM_SUCCESS; }
static bool write4(size_t i, uint16_t address, uint32_t value) { uint8_t e = 0; return bus->write4ByteTxRx(port, ARM_IDS[i], address, value, &e) == COMM_SUCCESS; }
static bool read1(size_t i, uint16_t address, uint8_t *value) { uint8_t e = 0; return bus->read1ByteTxRx(port, ARM_IDS[i], address, value, &e) == COMM_SUCCESS; }
static bool answers(size_t i, uint16_t *model) { uint8_t e = 0; return bus->ping(port, ARM_IDS[i], model, &e) == COMM_SUCCESS; }

// The goal becomes the place it has now. false: the place could not be read, and then the goal must not be touched: 0 would be half a turn away
static bool goal_here(size_t i) {
  uint8_t e = 0;
  uint32_t place = 0;
  if (bus->read4ByteTxRx(port, ARM_IDS[i], ADDR_PRESENT_POSITION, &place, &e) != COMM_SUCCESS) return false;
  motors[i].goal = (int32_t)place;
  return write4(i, ADDR_GOAL_POSITION, place);
}

// Torque on, without a jump. slowly: after its torque was lost the next A may be far away
static bool enable(size_t i, bool slowly) {
  motors[i].torque = true;
  if (is_gripper(i)) write2(i, ADDR_GOAL_CURRENT, (uint16_t)(GRIPPER_GOAL_CURRENT_MA / 2.69f + 0.5f));
  if (!goal_here(i)) return false;
  if (slowly && !is_gripper(i) && write4(i, ADDR_PROFILE_VELOCITY, ARM_RECOVER_PROFILE_VELOCITY)) motors[i].recover_since = millis() | 1;
  return write1(i, ADDR_TORQUE_ENABLE, 1);
}

static bool set_up(size_t i, bool slowly) {
  uint16_t model = 0;
  uint8_t v = 0;
  if (!answers(i, &model)) return false;
  const uint8_t mode = is_gripper(i) ? OP_CURRENT_POSITION : OP_POSITION;
  // EEPROM can only be written without torque: only when it is different, so that the leg does not drop and the EEPROM does not wear
  const bool mode_ok = read1(i, ADDR_OPERATING_MODE, &v) && v == mode;
  const bool delay_ok = read1(i, ADDR_RETURN_DELAY, &v) && v == 0;
  if (!mode_ok || !delay_ok) write1(i, ADDR_TORQUE_ENABLE, 0);
  if (!mode_ok) write1(i, ADDR_OPERATING_MODE, mode);
  if (!delay_ok) write1(i, ADDR_RETURN_DELAY, 0);  // the 250 us of the factory would be added to each answer
  write2(i, ADDR_POSITION_P_GAIN, ARM_POSITION_P_GAIN);
  write2(i, ADDR_POSITION_I_GAIN, ARM_POSITION_I_GAIN);
  write2(i, ADDR_POSITION_D_GAIN, ARM_POSITION_D_GAIN);
  write4(i, ADDR_PROFILE_ACCELERATION, ARM_PROFILE_ACCELERATION);
  write4(i, ADDR_PROFILE_VELOCITY, ARM_PROFILE_VELOCITY);
  return !motors[i].torque || enable(i, slowly);
}

// "a,b,,c" -> out[] (empty or missing = NAN = keep). false: too many, or not a number
static bool parse_fields(char *text, float *out, size_t count) {
  size_t i = 0;
  while (true) {
    if (*text == ',' || *text == '\0') {
      out[i] = NAN;
    } else {
      char *end = nullptr;
      out[i] = strtof(text, &end);
      if (end == text || !isfinite(out[i])) return false;
      text = end;
    }
    ++i;
    if (*text == '\0') break;
    if (*text != ',') return false;
    ++text;
    if (i == count) return false;
  }
  for (; i < count; ++i) out[i] = NAN;
  return true;
}

static void on_goals(char *text) {
  float v[ARM_N];
  if (!parse_fields(text, v, ARM_N)) return;
  bool any = false;
  for (size_t i = 0; i < ARM_N; ++i) {
    if (isnan(v[i]) || !motors[i].torque || !motors[i].set_up) continue;
    const int32_t goal = constrain(lroundf(rad_to_ticks(is_gripper(i) ? finger_to_rad(v[i]) : v[i], ARM_DIR[i % ARM_MOTORS])), 0L, 4095L);
    if (goal == motors[i].goal) continue;
    motors[i].goal = goal;
    uint8_t data[4] = {(uint8_t)(goal & 0xFF), (uint8_t)((goal >> 8) & 0xFF), 0, 0};
    goals->addParam(ARM_IDS[i], data);
    any = true;
  }
  if (any) { goals->txPacket(); goals->clearParam(); }  // all motors start together
}

static void on_torque(bool on) {
  for (size_t i = 0; i < ARM_N; ++i) {
    motors[i].torque = on;
    if (!motors[i].set_up) continue;
    if (on) enable(i, false);  // the walk controller itself goes from the place the legs have
    else write1(i, ADDR_TORQUE_ENABLE, 0);
  }
}

static void read_error(size_t i) {
  uint8_t v = 0;
  motors[i].error = read1(i, ADDR_HW_ERROR_STATUS, &v) ? v : -1;
}

static void tell_errors() {
  Serial.print("F");
  for (size_t i = 0; i < ARM_N; ++i) { Serial.print(","); Serial.print(motors[i].error); motors[i].told_error = motors[i].error; }
  Serial.println();
  error_ms = millis();
  errors_told = true;
}

static void on_reboot(char *text) {
  float v[ARM_N];
  const bool all = text[0] == '\0';
  if (!all && !parse_fields(text, v, ARM_N)) return;
  bool pick[ARM_N];
  for (size_t i = 0; i < ARM_N; ++i) {
    uint8_t e = 0;
    pick[i] = all || (!isnan(v[i]) && v[i] != 0.0f);
    if (pick[i]) bus->reboot(port, ARM_IDS[i], &e);
  }
  delay(100);
  const uint32_t since = millis();
  for (size_t i = 0; i < ARM_N; ++i) {
    if (!pick[i]) continue;
    uint16_t model = 0;
    while (!answers(i, &model) && millis() - since < REBOOT_WAIT_MS) delay(20);
    motors[i].set_up = set_up(i, true);
    read_error(i);
  }
  tell_errors();
}

// Motors that do not answer yet (12 V off, a cable): every 5 s, each of them stops the loop for a moment
static void search() {
  bool missing = false;
  for (size_t i = 0; i < ARM_N; ++i) missing |= !motors[i].set_up;
  if (!missing || millis() - search_ms < ARM_RETRY_MS) return;
  search_ms = millis();
  Serial.print("D");
  for (size_t i = 0; i < ARM_N; ++i) {
    uint16_t model = 0;
    const bool ok = answers(i, &model);
    Serial.print(","); Serial.print(ARM_IDS[i]); Serial.print(":");
    if (ok) Serial.print(model); else Serial.print("x");
    if (ok && !motors[i].set_up) motors[i].set_up = set_up(i, false);
  }
  Serial.println();
}

// Every 0.5 s: errors, temperatures, motors that lost their torque because the 12 V was away
static void check() {
  const uint32_t now = millis();
  if (now - check_ms < ARM_CHECK_MS) return;
  check_ms = now;
  bool changed = false, bad = false;
  for (size_t i = 0; i < ARM_N; ++i) {
    Motor &motor = motors[i];
    uint8_t v = 0;
    read_error(i);
    changed |= motor.error != motor.told_error, bad |= motor.error != 0;
    motor.temperature = motor.error >= 0 && read1(i, ADDR_PRESENT_TEMP, &v) ? v : -1;
    if (motor.error < 0 || !motor.set_up) continue;
    if (motor.recover_since && (labs(motor.present.position - motor.goal) < 33 || now - motor.recover_since > 10000)) {  // 0.05 rad
      if (write4(i, ADDR_PROFILE_VELOCITY, ARM_PROFILE_VELOCITY)) motor.recover_since = 0;
    }
    if (motor.torque && motor.error == 0 && read1(i, ADDR_TORQUE_ENABLE, &v) && v == 0) set_up(i, true);  // after a hardware error only AR
  }
  if (!errors_told || changed || now - error_ms >= (bad ? ERR_REPEAT_MS : ERR_REFRESH_MS)) tell_errors();
}

static void tell_state() {
  Serial.print("M");
  for (size_t i = 0; i < ARM_N; ++i) {
    Motor &motor = motors[i];
    uint8_t e = 0;
    Present now;
    if (motor.set_up && bus->readTxRx(port, ARM_IDS[i], ADDR_PRESENT_CURRENT, sizeof(now), (uint8_t *)&now, &e) == COMM_SUCCESS) motor.present = now, motor.seen = true;
    float place = NAN, speed = NAN, current = NAN;
    if (motor.seen) {
      const float dir = ARM_DIR[i % ARM_MOTORS];
      place = ticks_to_rad(motor.present.position, dir);
      speed = dir * motor.present.velocity * RAD_S_PER_UNIT;
      current = dir * motor.present.current * A_PER_UNIT;
      if (is_gripper(i)) {
        speed *= (rad_to_finger(place + 0.01f) - rad_to_finger(place - 0.01f)) / 0.02f;  // m/rad
        place = rad_to_finger(place);
      }
    }
    Serial.print(","); Serial.print(place, 5);
    Serial.print(","); Serial.print(speed, 5);
    Serial.print(","); Serial.print(current, 4);
  }
  for (size_t i = 0; i < ARM_N; ++i) { Serial.print(","); Serial.print(motors[i].temperature); }
  Serial.println();

  Serial.print("S,0,0,0,0,"); Serial.print(millis()); Serial.print(",0,0,0,0,");
  Serial.println(getPowerInVoltage(), 2);

  Serial.print("I");
  for (int i = 0; i < 3; i++) { Serial.print(","); Serial.print(imu.SEN.gyroADC[i] * GYRO_FACTOR, 5); }
  for (int i = 0; i < 3; i++) { Serial.print(","); Serial.print(imu.SEN.accADC[i] * ACCEL_FACTOR, 4); }
  for (int i = 0; i < 4; i++) { Serial.print(","); Serial.print(imu.quat[i], 5); }
  Serial.println();
}

static void handle_line(char *line) {
  if (strcmp(line, "AT,1") == 0) on_torque(true);
  else if (strcmp(line, "AT,0") == 0) on_torque(false);
  else if (strcmp(line, "AR") == 0) on_reboot(line + 2);
  else if (strncmp(line, "AR,", 3) == 0) on_reboot(line + 3);
  else if (strncmp(line, "A,", 2) == 0) on_goals(line + 2);
  else if (line[0] == 'B' && (line[1] == '\0' || line[1] == ',')) {
    const char *comma = line[1] == ',' ? strchr(line + 2, ',') : NULL;
    const long hz = line[1] == ',' ? atol(line + 2) : 2000, ms = comma != NULL ? atol(comma + 1) : 150;
    tone(BDPIN_BUZZER, (unsigned int)constrain(hz, 100L, 8000L), (unsigned long)constrain(ms, 10L, 2000L));
  }
}

static void poll_serial() {
  static char buf[192];        // A with ten goals has up to 100 characters
  static size_t len = 0;
  static bool too_long = false;
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      buf[len] = '\0';
      if (len > 0 && !too_long) handle_line(buf);
      len = 0, too_long = false;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    } else {
      too_long = true;         // the rest of it is not a line of its own
    }
  }
}

void setup() {
  Serial.begin(115200);
  port = dynamixel::PortHandler::getPortHandler(DXL_BUS_NAME);
  bus = dynamixel::PacketHandler::getPacketHandler(DXL_PROTOCOL);
  port->openPort();
  port->setBaudRate(DXL_BAUD);
  goals = new dynamixel::GroupSyncWrite(port, bus, ADDR_GOAL_POSITION, 4);
  for (size_t i = 0; i < ARM_N; ++i) {
    motors[i] = Motor();
    motors[i].torque = true, motors[i].temperature = -1;
    motors[i].set_up = set_up(i, false);
  }

  imu.begin();
  imu.SEN.gyro_cali_start();
  while (!imu.SEN.gyro_cali_get_done()) imu.update();  // about 2 s, at rest
  tone(BDPIN_BUZZER, 523, 120);                        // ready
}

void loop() {
  poll_serial();
  imu.update();  // at most 200 Hz by itself
  search();
  check();
  if (millis() - status_ms >= 1000 / STATUS_HZ) {
    status_ms = millis();
    tell_state();
  }
}
