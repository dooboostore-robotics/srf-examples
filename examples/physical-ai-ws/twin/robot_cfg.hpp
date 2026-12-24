#pragma once
// 이 로봇에 대해 srf-twin 에 넘기는 것: 관절 이름 · 라이다 자리 · 손끝. 물리값의 표는 simulator/robot/robot_physics.hpp
#include <filesystem>
#include <string>
#include <vector>

#include "engine/robot_config.hpp"
#include "srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp"
#include "srf_twin/calibration/fingertip.hpp"
#include "srf_twin/calibration/scan_match.hpp"

namespace physical_ai::twin {

inline const std::vector<std::string> kArmJoints{"joint1", "joint2", "joint3", "joint4"}, kGripperJoints{"gripper_left_joint", "gripper_right_joint"}, kWheelJoints{"wheel_left_joint", "wheel_right_joint"};
inline constexpr srf_twin::Lidar kLidar{srf_simulator::robots::robotis::TurtleBot3Manipulation::kLidarMountX, 0.35};  // 0.35 m 안은 제 팔
inline constexpr double kReadingPeriod = 0.05;  // s, 모터 상태는 20 Hz 로 읽힌다 (joint_states 는 100 Hz)

inline srf_twin::Fingertip fingertip() { return {read_urdf(), std::filesystem::path(PHYSICAL_AI_URDF).parent_path().string(), "end_effector_link", kArmJoints}; }

}  // namespace physical_ai::twin
