#pragma once
// The two legs of one board: two ROBOTIS OpenMANIPULATOR-X, 4 joints + gripper each.
//   Reference: https://docs.robotis.com/docs/systems/openmanipulator_x/overview/
#include <stddef.h>
#include <stdint.h>

// Motor IDs. The arm as it is delivered has 11 ~ 15. The second arm on the same board: 21 ~ 25, set once with DYNAMIXEL Wizard.
// Left board: 11 ~ 15 = FL, 21 ~ 25 = RL. Right board: 11 ~ 15 = FR, 21 ~ 25 = RR
constexpr uint8_t ARM_IDS[] = {11, 12, 13, 14, 15, 21, 22, 23, 24, 25};   // joint1~4, gripper, twice
constexpr size_t ARM_N = sizeof(ARM_IDS) / sizeof(ARM_IDS[0]);
constexpr size_t ARM_MOTORS = 5;                    // of one arm, the last is the gripper
constexpr bool is_gripper(size_t i) { return i % ARM_MOTORS == ARM_MOTORS - 1; }
// Joint signs (0 rad = servo center 2048). TODO: verify each joint on the real one before the 12 V is on with a load
constexpr float ARM_DIR[ARM_MOTORS] = {1, 1, 1, 1, 1};

// Gripper — protocol value is one finger [m] (0 = closed, + = open). Linkage is nonlinear vs servo angle → piecewise linear over a measured table
constexpr size_t GRIPPER_TABLE = 5;
constexpr float GRIPPER_FINGER_M[GRIPPER_TABLE] = {0.0f, 0.0035f, 0.005f, 0.009f, 0.0275f};    // ascending
constexpr float GRIPPER_SERVO_RAD[GRIPPER_TABLE] = {1.0068f, 0.6f, 0.4998f, 0.12f, -1.637f};   // larger servo angle = more closed
constexpr float GRIPPER_GOAL_CURRENT_MA = 600.0f;   // default grip force limit (current-based position mode). TODO measure

constexpr uint32_t ARM_CHECK_MS = 500;              // error/temperature/torque check period
constexpr uint32_t ARM_RETRY_MS = 5000;             // re-search interval when the arm is absent (ping briefly blocks loop, so rarely)
constexpr uint32_t ARM_RECOVER_PROFILE_VELOCITY = 20;   // speed limit when returning to the commanded pose after torque recovery (×0.229 rpm)
// As fast as the motor is (XM430-W350: 46 rpm at 12 V): a step needs 4.3 rad/s. configs/simulator/robots/chameleon.yaml has the same as profile_speed and profile_acceleration
constexpr uint32_t ARM_PROFILE_VELOCITY = 210;      // 0.229 rpm/unit -> 4.8 rad/s (the chameleon asks for less)
constexpr uint32_t ARM_PROFILE_ACCELERATION = 200;  // 214.577 rev/min2 per unit -> 74.9 rad/s2
// How stiff a joint is: P / 128 * 652 tick/rad * 0.113 % duty * 4.1 N m = 0.0236 P N m/rad. 800 (the factory value) -> 19, the `gain` in configs/simulator/robots/chameleon.yaml and the parameter walk_controller.stiffness
constexpr uint16_t ARM_POSITION_P_GAIN = 800;
constexpr uint16_t ARM_POSITION_I_GAIN = 0;         // the walk controller makes up for the weight: it knows which foot is in the air, the motor does not
constexpr uint16_t ARM_POSITION_D_GAIN = 0;

// XM430 control table (the others are in chameleon_opencr.ino)
constexpr uint16_t ADDR_RETURN_DELAY = 9;
constexpr uint16_t ADDR_POSITION_D_GAIN = 80;
constexpr uint16_t ADDR_POSITION_I_GAIN = 82;
constexpr uint16_t ADDR_POSITION_P_GAIN = 84;
constexpr uint16_t ADDR_GOAL_CURRENT = 102;
constexpr uint16_t ADDR_PROFILE_ACCELERATION = 108;
constexpr uint16_t ADDR_PROFILE_VELOCITY = 112;
constexpr uint16_t ADDR_GOAL_POSITION = 116;
constexpr uint8_t OP_POSITION = 3;
constexpr uint8_t OP_CURRENT_POSITION = 5;
