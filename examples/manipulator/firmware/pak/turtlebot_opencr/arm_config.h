#pragma once
// Arm config — ROBOTIS OpenMANIPULATOR-X standard 4 joints + gripper (no wrist roll).
//   Reference: https://docs.robotis.com/docs/systems/openmanipulator_x/overview/
#include <stddef.h>
#include <stdint.h>

// Motor IDs — preset with DYNAMIXEL Wizard (wheels are 1·2).
// OpenMANIPULATOR-X standard: joint1~4 = 11~14, gripper = 15.
constexpr uint8_t ARM_IDS[] = {11, 12, 13, 14, 15};   // joint1~4, gripper (last)
constexpr size_t ARM_N = sizeof(ARM_IDS) / sizeof(ARM_IDS[0]);
constexpr size_t ARM_GRIPPER = ARM_N - 1;
// Joint signs (0 rad = servo center 2048). TODO: verify each joint on the real robot — zero offsets live in the SBC URDF
constexpr float ARM_DIR[ARM_GRIPPER] = {1, 1, 1, 1};
// joint1 zero = front (lidar side). Motor Homing Offset 2020 (EEPROM) puts front at 2048 — the encoder seam is near the front, so
// use Extended Position mode and let the firmware track turns: reads stay within one turn (±180°), goals are sent on the current turn
// → it never crosses directly behind (±180°).
constexpr bool ARM_WRAP[ARM_GRIPPER] = {true, false, false, false};
constexpr float ARM_WRAP_LIMIT_RAD = 3.14159265f;   // ±180° (limit removed, was ±162°) — Extended mode ignores the motor's Min/Max Position Limit

// Gripper — protocol value is one finger [m] (0 = closed, + = open). Linkage is nonlinear vs servo angle → piecewise linear over a measured table
constexpr size_t GRIPPER_TABLE = 5;
constexpr float GRIPPER_FINGER_M[GRIPPER_TABLE] = {0.0f, 0.0035f, 0.005f, 0.009f, 0.0275f};    // ascending
constexpr float GRIPPER_SERVO_RAD[GRIPPER_TABLE] = {1.0068f, 0.6f, 0.4998f, 0.12f, -1.637f};   // larger servo angle = more closed
constexpr float GRIPPER_GOAL_CURRENT_MA = 600.0f;   // default grip force limit (current-based position mode). TODO measure
constexpr float GRIPPER_CURRENT_MIN_MA = 2.69f;     // 1 Goal Current unit
constexpr float GRIPPER_CURRENT_MAX_MA = 1200.0f;

constexpr uint32_t ARM_CHECK_MS = 500;              // error/temperature/torque check period
constexpr uint32_t ARM_RETRY_MS = 5000;             // re-search interval when the arm is absent (ping briefly blocks loop, so rarely)
constexpr uint32_t ARM_CMD_TIMEOUT_MS = 1500;       // after the last A, hold the current pose once this elapses (so Wi-Fi delay > 500 ms doesn't stop motion midway)
constexpr uint32_t ARM_RECOVER_PROFILE_VELOCITY = 20;   // speed limit when returning to the commanded pose after torque recovery (×0.229 rpm)
// Don't shake the servo on repeated identical goals: ignore changes smaller than this.
constexpr float ARM_GOAL_HYSTERESIS_RAW = 2.0f;     // [tick] (about 0.003 rad = 0.17°)
// Servo's own velocity/acceleration ramp + position PID. Default P=800 can oscillate slightly under arm weight, so lowered.
constexpr uint32_t ARM_PROFILE_VELOCITY = 60;       // 0.229 rpm/unit → about 1.44 rad/s
constexpr uint32_t ARM_PROFILE_ACCELERATION = 20;   // about 7.5 rad/s²
constexpr uint16_t ARM_POSITION_P_GAIN = 500;
constexpr uint16_t ARM_POSITION_I_GAIN = 0;
constexpr uint16_t ARM_POSITION_I_GAIN_LOADED = 30;  // joint2·3: P alone can't reach the goal against gravity — a small I reduces settling error. Lower it if it oscillates
constexpr uint16_t ARM_POSITION_D_GAIN = 0;

// XM430 control table (addresses shared with the wheels are already in turtlebot_opencr.ino)
constexpr uint16_t ADDR_RETURN_DELAY = 9;
constexpr uint16_t ADDR_POSITION_D_GAIN = 80;
constexpr uint16_t ADDR_POSITION_I_GAIN = 82;
constexpr uint16_t ADDR_POSITION_P_GAIN = 84;
constexpr uint16_t ADDR_GOAL_CURRENT = 102;
constexpr uint16_t ADDR_PROFILE_ACCELERATION = 108;
constexpr uint16_t ADDR_PROFILE_VELOCITY = 112;
constexpr uint16_t ADDR_GOAL_POSITION = 116;
constexpr uint8_t OP_POSITION = 3;
constexpr uint8_t OP_EXTENDED_POSITION = 4;
constexpr uint8_t OP_CURRENT_POSITION = 5;
