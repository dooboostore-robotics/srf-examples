// 터틀봇 위의 RealSense (근사): 몸은 srf_simulator::robots::Drone 을 카메라 높이 0.30 m 에 두고 차동 구동처럼 (앞 · 제자리 회전만) 움직인다.
//   shortcut: 물리 월드의 TurtleBot3WafflePi 는 office 바닥 x ≈ 2.1 m 에서 바퀴가 헛돌고 못 나간다 (2026-12-21, 잡음 없이도) — 그 원인을 찾으면 진짜 몸으로 바꾼다.
//   바퀴 odom 은 main.cpp 가 진실 움직임에 바퀴 오차 (거리 · 회전 배율 + 잡음) 를 섞어 odom → base_footprint 로 낸다. SLAM 은 점구름만 (라이다 안 씀).
#include "robots/robot.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_simulator/robots/drone/drone.hpp"

namespace {
using namespace srf_engine;

class WheelBodyNode final : public Node {
 public:
  WheelBodyNode(Context& context, srf_simulator::robots::Drone& body) : Node(context, "turtlebot_body") {
    subscribe<msgs::Twist>("cmd_vel", [&body](const msgs::Twist& twist) {
      msgs::Twist planar;  // 바퀴 달린 몸: 앞 · 회전만
      planar.linear.x = twist.linear.x, planar.angular.z = twist.angular.z;
      body.set_command(planar);
    }, QOS_COMMAND);
  }
};
}  // namespace

SimRobot make_turtlebot(const RobotArgs& a) {
  constexpr double kCameraHeight = 0.30;
  SimRobot r;
  auto* body = static_cast<srf_simulator::robots::Drone*>(a.world.add(std::make_unique<srf_simulator::robots::Drone>(a.noisy, 42U, kCameraHeight), a.start));
  r.robot = body;
  r.nodes.push_back(std::make_unique<WheelBodyNode>(a.context, *body));
  r.engine.robot_description = read_text(std::string(RGBD_SLAM_DESCRIPTION_DIR) + "/turtlebot.urdf");
  r.engine.hold_height = kCameraHeight;
  r.engine.wheel_odom = true;
  r.engine.linear_search_window = 0.2;  // 바퀴 odom 이 예상을 준다 — 손에 든 것보다 좁게
  r.engine.angular_search_window = 0.35;
  r.joints = [] { return std::map<std::string, double>{}; };
  r.camera_title = "터틀봇 위 RealSense";
  return r;
}

SimRobot make_turtlebot2(const RobotArgs& a) {
  SimRobot r = make_turtlebot(a);
  r.engine.robot_description = read_text(std::string(RGBD_SLAM_DESCRIPTION_DIR) + "/turtlebot2.urdf");
  r.engine.cameras = {"camera_front", "camera_rear"};
  r.engine.camera_points_topic = "concatenated/pointcloud";  // concatenate_data 가 둘을 base_link 로 합친 것 (바퀴 odom 으로 움직임 보정)
  r.engine.concatenate_fixed_frame = "odom";
  r.camera_title = "터틀봇 위 RealSense 둘 (앞 · 뒤)";
  return r;
}
