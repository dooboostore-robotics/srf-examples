// 터틀봇 + 팔 (OpenMANIPULATOR-X): OpenCR (바퀴 · IMU · 팔) + LDS (2D 라이다) + 손목 RealSense (30° 아래) — 팔을 움직이면 카메라가 따라간다. 몸은 recycling-ws 의 로봇 (pak · pa23) 과 같다. cartographer 는 scan + points
#include "panels/arm_panel.hpp"
#include "robots/robot.hpp"
#include "srf_simulator/robots/arm_robot.hpp"

SimRobot make_turtlebot_manipulator(const RobotArgs& a) {
  using Robot = srf_simulator::robots::ArmRobot;
  SimRobot r;
  auto config = srf_simulator::RobotConfig::load("package://srf_simulator/robots/turtlebot3_manipulation_robot.yaml", srf_simulator::with_simulator_package({}));
  config.arm->srdf = std::string(MULTI_CONTROL_DESCRIPTION_DIR) + "/multi_control_description/srdf/turtlebot3_manipulation.srdf";
  auto* robot = static_cast<Robot*>(a.world.add(std::make_unique<Robot>(config, std::string(MULTI_CONTROL_DESCRIPTION_DIR) + "/multi_control_description/urdf/turtlebot3_manipulation.urdf", a.noisy, 42U), a.start));
  r.robot = robot;
  r.opencr = std::make_unique<opencr_srf::sim::SimulatedOpenCr>(opencr_srf::sim::SimulatedOpenCrOptions{false, 42U, {}});  // 팔 관절 상태도 OpenCR 로 (→ joint_states)
  lds03_srf::sim::SimulatedLdsOptions lds;
  lds.noisy = false;
  r.lidar = std::make_unique<lds03_srf::sim::SimulatedLds>(lds);
  r.engine.robot_description = read_app_urdf("urdf/turtlebot3_manipulation.urdf");
  r.engine.camera_color_frame = "camera_color_optical_frame", r.engine.camera_depth_frame = "camera_depth_optical_frame";  // 손목 D435: 두 센서가 15 mm 떨어져 있다
  r.engine.gripper_mask = std::string(MULTI_CONTROL_CONFIGS_DIR) + "/sim_realsense_gripper_ignore_mask.json";  // recycling-ws 가 시뮬에서 잰 것
  // 손목 카메라에 비친 제 그리퍼 · 몸통이 2D 지도의 벽이 되지 않게: recycling-ws 의 engine/cartographer_parameters.hpp 와 같은 값
  r.engine.points_exclude_boxes = "end_effector_link:0,0,0,0.20,0.16,0.10;base_link:0,0,0.13,0.40,0.36,0.22";
  r.engine.points_self_filter_padding = 0.02;
  r.engine.points_min_range = 0.3;
  r.engine.points_max_range = 3.0;
  r.engine.points_floor_slope = 0.03;
  r.picam_link = "pi_camera_optical_frame";
  r.engine.wheel_radius = config.drive->wheel_radius;
  r.engine.wheel_separation = config.drive->wheel_separation;
  r.joints = [robot] { return robot->joint_positions(); };  // 바퀴 + 팔
  r.ui = [robot](const std::string& name) -> std::unique_ptr<srf_simulator::ISimUiPlugin> { return std::make_unique<ArmPanelPlugin>(*robot, name); };
  return r;
}
