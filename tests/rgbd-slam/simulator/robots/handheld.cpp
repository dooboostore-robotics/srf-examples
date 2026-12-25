// 손에 든 RealSense: 몸은 srf_simulator::robots::FlyingRobot (벽에 막히고, 앞 · 옆 · 위아래 · 제자리 회전을 하는 자유로운 몸) 이다.
//   바퀴 · IMU · odom 이 없다 — 드론의 odom 은 안 쓴다 (진짜 움직임을 SLAM 에 흘리지 않는다). 엔진이 odom → base_link 를 고정 TF 로 낸다.
//   손 흔들림 (hand_tremor.hpp) 은 카메라 자리에만 더한다: 몸은 명령대로 가고, 진실값 (sim/truth) 은 흔들린 카메라 자리다. --no-noise 면 없다.
//   cmd_vel → 몸: Viz 텔레옵 · 창의 키보드 (twist_mux → velocity_smoother) 와 걷기 (walker.hpp) 가 같은 길로 움직인다.
#include <algorithm>
#include <array>
#include <cmath>

#include "robots/hand_tremor.hpp"
#include "robots/robot.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"

namespace {
using namespace srf_engine;

class Handheld final : public srf_simulator::robots::FlyingRobot {
 public:
  Handheld(const srf_simulator::ObjectConfig& body, const srf_simulator::RobotConfig& robot, bool noisy, std::uint32_t seed, int waves) : FlyingRobot(body, robot, noisy, 42U), shaking_(noisy), tremor_(seed), waves_(waves) {}
  void tick(double time, double dt) override {
    if (shaking_ && dt > 0.0) {  // FlyingRobot::tick 안에서 카메라가 찍는다: 흔들림을 먼저, 빠르기는 지난 걸음의 것
      tremor_.step(std::remainder(pose.theta - last_.theta, 2.0 * M_PI) / dt, std::hypot(pose.x - last_.x, pose.y - last_.y) / dt, dt);
      last_ = pose;
    }
    wave_ = wave(time);
    FlyingRobot::tick(time, dt);
  }
  [[nodiscard]] msgs::Pose2D base_pose() const override {
    return {pose.x + tremor_.offset[0], pose.y + tremor_.offset[1], pose.theta + tremor_.offset[5] + wave_[2]};
  }
  [[nodiscard]] double base_height() const override { return z + tremor_.offset[2]; }
  [[nodiscard]] std::array<double, 2> base_tilt() const override { return {tremor_.offset[3] + wave_[0], tremor_.offset[4] + wave_[1]}; }

 private:
  [[nodiscard]] std::array<double, 3> wave(double time) const {  // roll · pitch · yaw (rad)
    constexpr double kStart = 5.0;
    const double t = time - kStart, each = kWavePeriod * waves_;
    if (waves_ <= 0 || t <= 0.0 || t >= 3.0 * each) return {};
    const int axis = static_cast<int>(t / each);
    const double in = t - axis * each, edge = std::clamp(2.0 * std::min(in, each - in), 0.0, 1.0);  // 처음과 끝은 부드럽게
    const double swing = edge * std::sin(2.0 * M_PI * in / kWavePeriod);
    if (axis == 0) return {0.0, 0.0, 30.0 * M_PI / 180.0 * swing};
    if (axis == 1) return {0.0, 25.0 * M_PI / 180.0 * swing, 0.0};
    return {25.0 * M_PI / 180.0 * swing, 0.0, 0.0};
  }

  bool shaking_;
  HandTremor tremor_;
  int waves_;
  std::array<double, 3> wave_{};
  msgs::Pose2D last_;
};

class BodyNode final : public Node {
 public:
  BodyNode(Context& context, srf_simulator::robots::FlyingRobot& body) : Node(context, "handheld_body") {
    subscribe<msgs::Twist>("cmd_vel", [&body](const msgs::Twist& twist) { body.set_command(twist); }, QOS_COMMAND);
  }
};
}  // namespace

std::unique_ptr<srf_simulator::robots::FlyingRobot> make_handheld_body(const srf_simulator::ObjectConfig& body, const srf_simulator::RobotConfig& robot, bool noisy, std::uint32_t seed, int waves) {
  return std::make_unique<Handheld>(body, robot, noisy, seed, waves);
}

SimRobot make_handheld(const RobotArgs& a) {
  SimRobot r;
  auto* body = &a.body;
  body->z = a.hold_height;  // 손에 든 채로 시작한다 — FlyingRobot 은 바닥 (z 0) 에서 0.5 m/s 로 떠올라, 첫 2.6 s 의 구름 (ICP 첫 장) 이 바닥 높이에서 찍혀 odom z 가 손 높이만큼 어긋났다
  r.robot = body;
  r.nodes.push_back(std::make_unique<BodyNode>(a.context, *body));
  r.engine.robot_description = read_text(std::string(RGBD_SLAM_DESCRIPTION_DIR) + "/handheld.urdf");
  const std::string tilt = "rpy=\"0 0.1745 0\"";  // camera_joint (실기 real/main.cpp 와 같은 자리)
  if (const auto at = r.engine.robot_description.find(tilt); at != std::string::npos)
    r.engine.robot_description.replace(at, tilt.size(), "rpy=\"0 " + std::to_string(a.tilt_deg * M_PI / 180.0) + " 0\"");
  r.engine.hold_height = a.hold_height;
  r.joints = [] { return std::map<std::string, double>{}; };
  r.camera_title = "손에 든 RealSense";
  return r;
}

SimRobot make_handheld2(const RobotArgs& a) {
  SimRobot r = make_handheld(a);
  r.engine.robot_description = read_text(std::string(RGBD_SLAM_DESCRIPTION_DIR) + "/handheld2.urdf");
  r.engine.cameras = {"camera_front", "camera_left"};
  r.engine.camera_points_topic = "merged/pointcloud";  // ICP odom · 재구성의 입력
  r.engine.merge_fixed_frame = "";  // odom 이 이 합친 구름 (ICP) 에서 나온다: 보정 없이 — 두 카메라는 같은 순간에 찍는다
  r.camera_title = "손에 든 RealSense 둘 (앞 · 왼쪽 60°)";
  return r;
}

SimRobot make_handheld4(const RobotArgs& a) {  // handheld2 와 같은 짜임에 카메라 넷 (0 · 90 · 180 · 270°) = 360° depth 고리
  SimRobot r = make_handheld2(a);
  r.engine.robot_description = read_text(std::string(RGBD_SLAM_DESCRIPTION_DIR) + "/handheld4.urdf");
  r.engine.cameras = {"camera_front", "camera_left", "camera_rear", "camera_right"};
  r.camera_title = "손에 든 RealSense 넷 (360° 고리)";
  return r;
}
