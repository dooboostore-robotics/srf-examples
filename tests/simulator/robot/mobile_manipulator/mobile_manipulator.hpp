#pragma once

#include <array>
#include <functional>
#include <memory>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "robot/mobile_manipulator/arm_tool.hpp"
#include "srf_simulator/robots/robot_builder.hpp"
#include "robot/mobile_manipulator/ur_arm.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_simulator/config/object_config.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/mounts/camera_mount.hpp"
#include "srf_simulator/robot.hpp"

namespace scenario {

// 바퀴 달린 이동 매니퓰레이터 (3D 물리 MuJoCo): 차동 구동 바닥 (구동 바퀴 둘 + 보조 바퀴 둘) 위에 기둥 — srf-simulator 가 주는 UR 팔의 조합.
//   기둥 위 = 큰 팔 (UR5e, 6축) · 기둥 양옆 받침 = 작은 팔 둘 (UR3e, 6축씩) (ur_arm.hpp). 팔 셋 끝마다 2손가락 그리퍼, 그리퍼 위 브래킷에 깊이 카메라
//   (큰 팔 = 컬러 + 깊이, 작은 팔 = 깊이). 카메라는 손가락이 화면에 안 들어오게 바깥으로 기울어 있다 (ur_arm.hpp).
//   관절 이름: 팔 접두사 (arm_ · left_ · right_) + shoulder_pan · shoulder_lift · elbow · wrist_1 · wrist_2 · wrist_3, 그리퍼 = 접두사 + gripper
//   (손가락이 벌어진 거리 m, 0 = 닫힘). IMU 하나 = 바닥 가운데. World::enable_physics() 를 먼저 켜야 한다.
enum class Camera { Main = 0, Left = 1, Right = 2 };

struct ImuReading {
  std::array<double, 3> accel{};  // m/s² (센서 프레임, 중력 포함 — 서 있으면 z 가 +9.8)
  std::array<double, 3> gyro{};   // rad/s
};

class MobileManipulator : public srf_simulator::SimulatorRobot {
 public:
  MobileManipulator();
  explicit MobileManipulator(const srf_simulator::ObjectConfig& body) : MobileManipulator() { configure(body); }  // 월드 파일의 이름 · 자리로

  void tick(double time, double dt) override;
  [[nodiscard]] std::string kind() const override { return "mobile_manipulator"; }
  [[nodiscard]] srf_simulator::RobotState state() const override;
  // 제자리로 (화면의 리셋 · 사람이 옮기기): 바닥 몸을 그 자리 · 방향으로 똑바로 세워 옮기고, 멈추고, 팔을 서 있는 자세로
  void move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) override;

  // 주행: 선속도 x (m/s, 앞 +) 와 각속도 z (rad/s, 왼쪽 +) — cmd_vel 과 같다. 0 이면 선다
  void set_command(const srf_engine::msgs::Twist& command);
  [[nodiscard]] srf_engine::msgs::Twist command() const;

  // 관절 이름 → 목표 (rad · 그리퍼는 m). 한계 안으로 자른다. 이름은 joint_names() 참고
  void set_joint_target(const std::string& joint, double value);
  [[nodiscard]] std::map<std::string, double> joint_positions() const;
  [[nodiscard]] static const std::vector<std::string>& joint_names();
  // 관절 한계 · 서 있는 자세 값 (rad · 그리퍼는 m) — 조종 패널 슬라이더가 쓴다. 모르는 이름이면 모두 0
  struct JointLimit {
    double lower = 0.0, upper = 0.0, stand = 0.0;
  };
  [[nodiscard]] static JointLimit joint_limit(const std::string& joint);
  [[nodiscard]] static std::string arm_prefix(Camera arm);
  // 실제 로봇 드라이버가 joint_states 로 내는 것과 같은 값: 몸의 모든 관절 (팔 · 손가락 둘 · 바퀴) 의 위치. 이름은 생성한 URDF 의 관절 이름과 같다
  [[nodiscard]] srf_engine::msgs::JointState joint_states() const;  // Main = "arm_", Left = "left_", Right = "right_"

  [[nodiscard]] ImuReading imu() const;
  // 월드 좌표의 카메라 (광학 프레임: z 앞 · x 오른쪽 · y 아래) · 그 카메라 팔의 손가락 끝 둘 · 카메라를 기울인 각 (도)
  [[nodiscard]] srf_engine::msgs::Transform camera_optical_pose(Camera camera) const;
  [[nodiscard]] std::array<srf_engine::msgs::Vector3, 2> fingertips(Camera arm) const;
  [[nodiscard]] double camera_tilt_deg(Camera camera) const;
  [[nodiscard]] static double camera_vertical_fov_deg(Camera camera);
  [[nodiscard]] double base_height() const;  // 바닥에서 바퀴 바닥 가운데까지 (m)
  [[nodiscard]] double upright() const;      // 바닥이 선 정도: 1 = 평평, 0 = 옆으로 누움

  // 카메라가 붙는 자리 (srf_simulator::mounts::CameraMount): 카메라마다 하나 — 실기처럼 장치 셋 (큰 팔 D435 급 · 작은 팔 둘 D405 급).
  //   하드웨어 시뮬 (realsense-srf/sim 의 시뮬 RealSense) 이 붙어 30 Hz 마다 장면을 찍는다. 관절값 = joint_states 의 이름 (URDF 와 같다)
  [[nodiscard]] srf_simulator::mounts::CameraMount& camera_mount(Camera camera) { return *mounts_[static_cast<std::size_t>(camera)]; }
  static constexpr double kCameraPeriod = 1.0 / 30.0;

  static constexpr double kMaxForward = 1.0, kMaxBackward = 0.5, kMaxTurn = 1.5;  // m/s · m/s · rad/s

 private:
  void attach_physics(srf_simulator::Physics& physics);
  void drive();  // 바퀴 목표 속도를 wheel_target_ 에 쓴다 (mutex_ 를 잡고 부른다)

  class WristCamera final : public srf_simulator::mounts::CameraMount {
   public:
    explicit WristCamera(const MobileManipulator& robot) : robot_(robot) {}
    void set_camera_callback(const void* camera, std::function<void(double)> callback) override;
    [[nodiscard]] srf_engine::msgs::Pose2D base_pose() const override { return robot_.pose; }
    [[nodiscard]] std::map<std::string, double> joint_positions() const override;
    void fire(double time) const;

   private:
    const MobileManipulator& robot_;
    mutable std::mutex mutex_;
    std::map<const void*, std::function<void(double)>> callbacks_;
  };
  std::array<std::unique_ptr<WristCamera>, 3> mounts_{std::make_unique<WristCamera>(*this), std::make_unique<WristCamera>(*this),
                                                      std::make_unique<WristCamera>(*this)};
  double camera_accum_ = 0.0;
  bool attached_ = false;
  srf_engine::msgs::Twist command_;
  std::array<double, 2> wheel_target_{};  // 왼쪽 · 오른쪽 바퀴 각속도 (rad/s)
  std::array<ArmTool, 3> arms_;  // 팔마다의 도구 (그리퍼 · 카메라) 이름
  mutable std::mutex mutex_;  // 아래 값들: tick (시뮬레이션 스레드) 이 쓰고 화면 · 읽는 쪽이 읽는다
  std::map<std::string, double> target_;
  std::vector<srf_simulator::robots::GeomVisual> geoms_;
  std::vector<srf_simulator::RobotVisual> visuals_;
  std::map<std::string, double> joints_;
  std::map<std::string, double> all_joints_;  // 몸의 모든 hinge · slide 관절
  ImuReading imu_{};
  std::array<srf_engine::msgs::Transform, 3> cameras_{};
  std::array<std::array<srf_engine::msgs::Vector3, 2>, 3> tips_{};
  double base_height_ = 0.0, upright_ = 1.0;
};

}  // namespace scenario
