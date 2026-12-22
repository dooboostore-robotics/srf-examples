// 손에 든 3D 라이다 (--body handheld_lidar): 몸은 handheld 와 같은 Drone (걷는 몸 · 손 흔들림), 장치는 srf-simulator 의 시뮬 3D 라이다 (sensors/lidar_3d.hpp, Livox Mid-360 꼴) 하나.
//   카메라 · IMU 가 없다 — odom 은 이 구름의 ICP (IcpOdometryNode), SLAM 은 같은 구름을 cartographer 가 바닥에 눌러 쓴다 (engine 의 lidar).
//   구름: livox/lidar (frame livox_frame, x · y · z · intensity · time) — 실기 livox_ros_driver2 의 PointCloud2 와 같은 토픽 · 프레임 이름.
//   라이다 자리 = 몸 (2D 자세 + 높이) · URDF (handheld_lidar.urdf 의 livox_joint: 손 위 0.12 m, 앞으로 30°) — 걸음마다 넘겨 장 안의 움직임이 번진다.
#include "robots/robot.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/robots/drone/drone.hpp"
#include "srf_simulator/sensors/lidar_3d.hpp"

SimRobot make_handheld_lidar(const RobotArgs& a) {
  SimRobot r = make_handheld(a);
  r.engine.robot_description = read_text(std::string(RGBD_SLAM_DESCRIPTION_DIR) + "/handheld_lidar.urdf");
  r.engine.lidar = true;
  r.engine.linear_search_window = 0.5;  // 360° 라이다 CT odom 이 정확해 넓은 창이 낫다: 녹화 재생 office 0.095 → 0.075 m, 거절 49 → 0 (좁은 0.1 m · 6° 대비)
  r.engine.angular_search_window = 0.5;
  r.engine.camera_points_topic = "livox/lidar";
  r.camera_title = "손에 든 3D 라이다 (Mid-360 꼴)";

  srf_simulator::sensors::Lidar3dOptions o;  // 기본 = Mid-360. 명령줄로만 바꾼다
  o.pattern = a.args.get("--lidar-pattern", std::string("nonrepetitive")) == "rings" ? srf_simulator::sensors::Lidar3dOptions::Pattern::Rings
                                                                                     : srf_simulator::sensors::Lidar3dOptions::Pattern::NonRepetitive;
  o.points_per_scan = a.args.get("--lidar-rays", o.points_per_scan);
  o.rings = a.args.get("--lidar-rings", o.rings);
  o.noisy = a.noisy;
  o.seed = static_cast<std::uint32_t>(a.args.get("--seed", 42));
  auto* body = static_cast<srf_simulator::robots::Drone*>(r.robot);
  const auto urdf = srf_engine::parse_urdf(r.engine.robot_description);
  r.nodes.push_back(std::make_unique<srf_engine::Node>(a.context, "livox_lidar"));
  auto lidar = std::make_unique<srf_simulator::sensors::SimulatedLidar3d>(
      o,
      [body, urdf] {  // 시뮬레이션 스레드: 몸 (base_footprint 를 2D 자세 · 높이에) → livox_frame
        const auto base = body->base_pose();
        const auto [roll, pitch] = body->base_tilt();
        const auto pose = srf_simulator::render::Pose::rpy({base.x, base.y, body->base_height()}, {0.0, 0.0, base.theta}) *
                          srf_simulator::render::Pose::rpy({0.0, 0.0, 0.0}, {roll, pitch, 0.0}) * srf_simulator::render::forward_kinematics(urdf, {}, {}).at("livox_frame");
        srf_simulator::sensors::SensorPose p;
        p.r = pose.r;
        p.t = {pose.t.x, pose.t.y, pose.t.z};
        return p;
      },
      [node = r.nodes.back().get(), topic = r.engine.camera_points_topic](const srf_engine::msgs::PointCloud2& cloud) { node->publish(topic, cloud, srf_engine::QOS_SENSOR_DATA); });
  std::printf("[rgbd_slam_sim] 3D 라이다: %s\n", lidar->summary().c_str());
  r.sensors.push_back(std::move(lidar));
  return r;
}
