#pragma once
// 시뮬레이터 시나리오: 월드 + 로봇 + 시간별 명령 + 끝났을 때의 판정.
// ctest (simulator.cpp) 는 창 없이 빠르게, 창 앱 (main.cpp) 은 같은 것을 실시간으로 돌린다 — 장면은 여기 한 곳에만 있다.
// libs/srf-simulator 의 공개 헤더만 쓴다 (World · 로봇 · set_command). 새 시나리오는 all() 에 하나 더하면 둘 다에 나온다.
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/robots/flying_robot.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"
#include "srf_simulator/robots/wheeled_robot.hpp"
#include "robot/mobile_manipulator/mobile_manipulator.hpp"
#include "srf_simulator/world.hpp"

namespace scenario {

struct Scenario {
  std::string name;
  std::string about;
  double seconds = 0.0;  // 시뮬레이션 초
  std::function<srf_simulator::SimulatorRobot*(srf_simulator::World&)> build;     // 월드를 채우고 로봇을 돌려준다 (월드가 가진다)
  std::function<void(srf_simulator::SimulatorRobot&, double)> drive;              // 스텝마다 (t = 시뮬레이션 초)
  std::function<std::string(srf_simulator::SimulatorRobot&)> verdict;             // 끝난 뒤: 빈 문자열 = 통과, 아니면 이유
  std::function<std::unique_ptr<srf_simulator::World>()> make_world;              // 비우면 빈 World (파일의 월드면 library_world)
};

inline std::unique_ptr<srf_simulator::World> new_world(const Scenario& scene) {
  return scene.make_world ? scene.make_world() : std::make_unique<srf_simulator::World>();
}

// srf-simulator 가 주는 월드 · 로봇
inline std::unique_ptr<srf_simulator::World> library_world(const std::string& name) {
  return std::make_unique<srf_simulator::World>(srf_simulator::WorldConfig::load("package://srf_simulator/worlds/" + name + ".yaml", srf_simulator::with_simulator_package({})));
}
template <class Robot>
std::unique_ptr<Robot> library_robot(const std::string& name, const std::string& urdf) {
  return std::make_unique<Robot>(srf_simulator::RobotConfig::load("package://srf_simulator/robots/" + name + "_robot.yaml", srf_simulator::with_simulator_package({})), srf_simulator::robots::robots_directory() + "/" + urdf);
}

inline std::string expect_near(const char* what, double expected, double actual, double tolerance) {
  if (std::fabs(expected - actual) <= tolerance) return {};
  return std::string(what) + ": " + std::to_string(actual) + " (기대 " + std::to_string(expected) + " ± " + std::to_string(tolerance) + ")";
}

inline std::vector<Scenario> all() {
  using namespace srf_simulator;
  std::vector<Scenario> list;

  list.push_back({
      "drone_walls", "드론: 2 초 뜬 뒤 앞으로 — 낮은 턱 (10 cm) 은 넘고 높은 벽 (1 m) 앞에서 선다, 이어서 0.2 m/s 로 1 초 오른다", 9.0,
      [](World& world) -> SimulatorRobot* {
        world.add_wall({0.6, 0.0, 0.05, 1.0, 0.10});
        world.add_wall({1.6, 0.0, 0.05, 1.0, 1.00});
        return static_cast<SimulatorRobot*>(world.add(library_robot<robots::FlyingRobot>("drone", "drone_description/urdf/drone.urdf")));
      },
      [](SimulatorRobot& robot, double t) {
        auto& drone = static_cast<robots::FlyingRobot&>(robot);
        if (t < 2.0) drone.set_command({});
        else if (t < 8.0) drone.set_command({{0.5, 0.0, 0.0}, {0.0, 0.0, 0.0}});
        else drone.set_command({{0.0, 0.0, 0.2}, {0.0, 0.0, 0.0}});
      },
      [](SimulatorRobot& robot) {
        std::string why = expect_near("벽 앞 x", 1.55 - static_cast<robots::FlyingRobot&>(robot).robot().body.radius, robot.pose.x, 2e-2);
        if (why.empty()) why = expect_near("고도 z", 0.5, robot.z, 2e-2);
        return why;
      }, {}});

  list.push_back({
      "turtlebot_wall", "터틀봇: 0.2 m/s 로 곧장 — 벽에 막혀 서고 (뚫지 않는다) 옆으로 새지 않는다", 8.0,
      [](World& world) -> SimulatorRobot* {
        world.add_wall({1.2, 0.0, 0.05, 1.0, 0.5});
        return static_cast<SimulatorRobot*>(world.add(library_robot<robots::WheeledRobot>("turtlebot3_waffle_pi", "robotis/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf"), srf_engine::msgs::Pose2D{0.0, 0.0, 0.0}));
      },
      [](SimulatorRobot& robot, double) { static_cast<robots::WheeledRobot&>(robot).set_command({{0.2, 0.0, 0.0}, {0.0, 0.0, 0.0}}); },
      [](SimulatorRobot& robot) {
        if (robot.pose.x < 0.6) return std::string("움직이지 않았다: x = ") + std::to_string(robot.pose.x);
        if (robot.pose.x > 1.15) return std::string("벽을 뚫었다: x = ") + std::to_string(robot.pose.x);
        return expect_near("옆으로 샌 y", 0.0, robot.pose.y, 5e-2);
      }, {}});

  list.push_back({
      "office_stand", "사무실 (30 x 18 m, 물리): 휴머노이드를 복도 (1, 8) 에 세워 둔다 — 5 초 동안 넘어지지 않고, 주변 물체 (의자 · 상자 · 통) 는 제자리에 가만히 있다", 5.0,
      [](World& world) -> SimulatorRobot* { return static_cast<SimulatorRobot*>(world.add(std::make_unique<MobileManipulator>(), srf_engine::msgs::Pose2D{1.0, 8.0, 0.0})); },
      [](SimulatorRobot&, double) {},
      [](SimulatorRobot& robot) {
        auto& human = static_cast<MobileManipulator&>(robot);
        std::string why = expect_near("바닥 높이", 0.15, human.base_height(), 0.03);
        if (why.empty() && human.upright() < 0.97) why = "몸통이 기울었다: upright = " + std::to_string(human.upright());
        if (why.empty()) why = expect_near("x", 1.0, robot.pose.x, 0.1);
        return why;
      },
      [] { return library_world("office"); }});

  list.push_back({
      "coworking_stand", "코워킹 사무실 (22 x 14 m, 사진을 보고 재구성): 이동 매니퓰레이터를 곡선 책상 뒤 (9, 5.3) 에 세워 둔다 — 5 초 동안 넘어지지 않는다", 5.0,
      [](World& world) -> SimulatorRobot* { return static_cast<SimulatorRobot*>(world.add(std::make_unique<MobileManipulator>(), srf_engine::msgs::Pose2D{9.0, 5.3, 0.0})); },
      [](SimulatorRobot&, double) {},
      [](SimulatorRobot& robot) {
        auto& human = static_cast<MobileManipulator&>(robot);
        std::string why = expect_near("바닥 높이", 0.15, human.base_height(), 0.03);
        if (why.empty() && human.upright() < 0.97) why = "몸통이 기울었다: upright = " + std::to_string(human.upright());
        return why;
      },
      [] { return library_world("coworking"); }});

  list.push_back({
      "mobile_stand", "이동 매니퓰레이터: 5 초 동안 서 있다 — 팔마다 6축, IMU 정지, 카메라 셋은 그리퍼 위에서 앞을 보고 손가락 끝이 화면 (세로 화각) 밖에 있다", 5.0,
      [](World& world) -> SimulatorRobot* {
        world.enable_physics();
        return static_cast<SimulatorRobot*>(world.add(std::make_unique<MobileManipulator>(), srf_engine::msgs::Pose2D{0.0, 0.0, 0.0}));
      },
      [](SimulatorRobot&, double) {},
      [](SimulatorRobot& robot) {
        auto& m = static_cast<MobileManipulator&>(robot);
        std::string why = expect_near("바닥 높이", 0.15, m.base_height(), 0.03);
        if (why.empty() && m.upright() < 0.97) why = "기울었다: upright = " + std::to_string(m.upright());
        const auto imu = m.imu();
        if (why.empty()) why = expect_near("IMU 가속도 z", 9.81, imu.accel[2], 1.0);
        if (why.empty()) why = expect_near("IMU 각속도", 0.0, std::fabs(imu.gyro[0]) + std::fabs(imu.gyro[1]) + std::fabs(imu.gyro[2]), 0.2);
        for (const auto cam : {Camera::Main, Camera::Left, Camera::Right}) {
          const std::string prefix = MobileManipulator::arm_prefix(cam);
          int axes = 0;
          for (const auto& [name, value] : m.joint_positions()) {
            (void)value;
            if (name.rfind(prefix, 0) == 0 && name != prefix + "gripper") ++axes;
          }
          if (why.empty() && axes != 6) why = prefix + " 팔 축 수가 6 이 아니다: " + std::to_string(axes);
          // 카메라 광학 프레임 (z 앞 · y 아래) 으로 손가락 끝을 옮겨, 세로 화각 밖 (아래) 인지 본다
          const auto pose = m.camera_optical_pose(cam);
          const srf_engine::msgs::Quaternion inverse{-pose.rotation.x, -pose.rotation.y, -pose.rotation.z, pose.rotation.w};
          const auto view = srf_engine::math::rotate(pose.rotation, srf_engine::msgs::Vector3{0, 0, 1});
          const auto up = srf_engine::math::rotate(pose.rotation, srf_engine::msgs::Vector3{0, -1, 0});
          const double half = MobileManipulator::camera_vertical_fov_deg(cam) / 2.0 * 3.14159265358979 / 180.0;
          const auto tips = m.fingertips(cam);
          std::printf("[mobile] %-6s camera (%.2f %.2f %.2f) view (%.2f %.2f %.2f) up (%.2f %.2f %.2f) tilt %.1f°  tips z %.2f %.2f\n", prefix.c_str(),
                      pose.translation.x, pose.translation.y, pose.translation.z, view.x, view.y, view.z, up.x, up.y, up.z, m.camera_tilt_deg(cam), tips[0].z,
                      tips[1].z);
          for (const auto& tip : tips) {
            const auto o = srf_engine::math::rotate(inverse, srf_engine::msgs::Vector3{tip.x - pose.translation.x, tip.y - pose.translation.y, tip.z - pose.translation.z});
            const double angle = std::atan2(o.y, o.z);  // + = 화면 아래쪽
            if (why.empty() && o.z > 0 && angle < half) why = prefix + " 카메라에 손가락이 보인다: 세로 각 " + std::to_string(angle * 57.2958) + "° < 반화각";
          }
          if (why.empty() && view.x < 0.5) why = prefix + " 카메라가 앞을 보지 않는다: view.x = " + std::to_string(view.x);
          if (why.empty() && pose.translation.z < std::max(tips[0].z, tips[1].z)) why = prefix + " 카메라가 그리퍼 위에 있지 않다";
        }
        return why;
      }, {}});

  list.push_back({
      "mobile_arm", "팔 관절 · 그리퍼 명령: 큰 팔 어깨를 돌리고 손목3 을 돌리고 그리퍼를 닫는다, 작은 팔 손목3 · 그리퍼도 움직인다 — 목표대로 가고 바닥은 안 넘어진다", 5.0,
      [](World& world) -> SimulatorRobot* {
        world.enable_physics();
        return static_cast<SimulatorRobot*>(world.add(std::make_unique<MobileManipulator>(), srf_engine::msgs::Pose2D{0.0, 0.0, 0.0}));
      },
      [](SimulatorRobot& robot, double t) {
        auto& m = static_cast<MobileManipulator&>(robot);
        if (t < 1.0) return;
        m.set_joint_target("arm_shoulder_pan", 1.0);
        m.set_joint_target("arm_wrist_3", 1.0);
        m.set_joint_target("right_wrist_3", -1.0);
        m.set_joint_target("arm_gripper", 0.0);
        m.set_joint_target("left_gripper", 0.025);
      },
      [](SimulatorRobot& robot) {
        auto& m = static_cast<MobileManipulator&>(robot);
        if (m.upright() < 0.95) return std::string("넘어졌다: upright = ") + std::to_string(m.upright());
        const auto joints = m.joint_positions();
        const auto off = [&](const char* name, double want, double tolerance) {
          return std::fabs(joints.at(name) - want) > tolerance ? std::string(name) + " = " + std::to_string(joints.at(name)) + " (목표 " + std::to_string(want) + ")"
                                                              : std::string();
        };
        for (const auto& why : {off("arm_shoulder_pan", 1.0, 0.05), off("arm_wrist_3", 1.0, 0.05), off("right_wrist_3", -1.0, 0.05),
                                off("arm_gripper", 0.0, 0.004), off("left_gripper", 0.025, 0.003)}) {
          if (!why.empty()) return why;
        }
        return std::string();
      }, {}});

  list.push_back({
      "mobile_drive", "이동 매니퓰레이터: 0.5 m/s 로 3 초 앞으로 간 뒤 제자리에서 돈다 — 넘어지지 않고 1.2 m 넘게 가고 방향이 바뀐다", 6.0,
      [](World& world) -> SimulatorRobot* {
        world.enable_physics();
        return static_cast<SimulatorRobot*>(world.add(std::make_unique<MobileManipulator>(), srf_engine::msgs::Pose2D{0.0, 0.0, 0.0}));
      },
      [](SimulatorRobot& robot, double t) {
        const srf_engine::msgs::Twist go{{0.5, 0.0, 0.0}, {0.0, 0.0, 0.0}}, spin{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.8}};
        static_cast<MobileManipulator&>(robot).set_command(t < 3.0 ? go : t < 6.0 ? spin : srf_engine::msgs::Twist{});
      },
      [](SimulatorRobot& robot) {
        auto& human = static_cast<MobileManipulator&>(robot);
        if (human.upright() < 0.95) return std::string("넘어졌다: upright = ") + std::to_string(human.upright());
        if (robot.pose.x < 1.2) return std::string("충분히 못 갔다: x = ") + std::to_string(robot.pose.x);
        if (std::fabs(robot.pose.y) > 0.3) return std::string("옆으로 샜다: y = ") + std::to_string(robot.pose.y);
        return std::fabs(robot.pose.theta) < 0.5 ? std::string("돌지 않았다: yaw = ") + std::to_string(robot.pose.theta) : std::string();
      }, {}});

  return list;
}

}  // namespace scenario
