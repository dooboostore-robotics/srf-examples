// 드론: 30° 내려다보는 RealSense, lidar3d 면 3D 라이다 (lidar/points) 도. OpenCR · 2D 라이다는 없다 (engine 에 그 장치를 안 넣는다) —
//   비행 컨트롤러는 드라이버 라이브러리가 없어 아래 DroneBridgeNode 가 그 자리를 한다.
//   카메라만: cartographer 는 재구성 노드의 points 만.   3D 라이다: cartographer 는 라이다 클라우드를 points 입력으로 받는다 (카메라는 map_surface 의 색)
//   --altitude M: 떠서 지키는 높이 (기본: 월드가 정한다 — room 0.3 · town 1.0)
#include "robots/robot.hpp"
#include "world/world_profile.hpp"
#include "srf_engine/qos.hpp"
#include "srf_simulator/robots/flying_robot.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
using namespace srf_engine;

// 드론과 srf 토픽을 잇는다 (비행 컨트롤러 자리): cmd_vel → 드론, 드론의 odom → odom 토픽 + TF (odom → base_footprint = 바닥에 내린 자리, → base_link = 높이)
class DroneBridgeNode final : public Node {
 public:
  DroneBridgeNode(Context& context, srf_simulator::robots::FlyingRobot& drone) : Node(context, "drone_bridge"), tf_(*this) {
    subscribe<msgs::Twist>("cmd_vel", [&drone](const msgs::Twist& twist) { drone.set_command(twist); }, QOS_COMMAND);
    drone.set_odom_callback([this](const msgs::Odometry& odom) {
      publish("odom", odom);
      msgs::TransformStamped ground, up;
      ground.header = odom.header;
      ground.child_frame_id = "base_footprint";
      ground.transform.translation = {odom.pose.pose.position.x, odom.pose.pose.position.y, 0.0};
      ground.transform.rotation = odom.pose.pose.orientation;
      up.header = {odom.header.stamp, "base_footprint"};
      up.child_frame_id = "base_link";
      up.transform.translation = {0.0, 0.0, odom.pose.pose.position.z};
      tf_.send_transform(ground);
      tf_.send_transform(up);
    });
  }

 private:
  srf_tf::TransformBroadcaster tf_;
};
}  // namespace

SimRobot make_drone(const RobotArgs& a, bool lidar3d) {
  SimRobot r;
  auto config = srf_simulator::RobotConfig::load("package://srf_simulator/robots/drone_robot.yaml", srf_simulator::with_simulator_package({}));
  config.fly->altitude = a.args.get("--altitude", a.profile.drone_altitude);
  auto* drone = static_cast<srf_simulator::robots::FlyingRobot*>(a.world.add(std::make_unique<srf_simulator::robots::FlyingRobot>(config, srf_simulator::robots::robots_directory() + "/drone_description/urdf/drone.urdf", a.noisy, 42U), a.start));
  r.robot = drone;  // 카메라 장착 자리 (CameraMount) 는 드론이 구현한다 — 떠 있는 높이까지
  r.drivers.push_back(std::make_unique<DroneBridgeNode>(a.context, *drone));
  r.engine.robot_description = read_app_urdf("urdf/drone.urdf");
  r.engine.points_topic = lidar3d ? "lidar/points" : POINTS_TOPIC_NAME;
  if (lidar3d) {  // 시뮬레이터 3D 라이다 (hardwares/lidar3d: ±45° · 3° 줄 · 5 m) 로 3D 지도의 옮겨진 물체 자국을 지운다
    r.engine.clear_cloud_topic = "lidar/points", r.engine.clear_miss_range = 5.0;
    r.engine.clear_miss_min_deg = -45.0, r.engine.clear_miss_max_deg = 45.0, r.engine.clear_miss_ring_deg = 3.0;
  }
  r.joints = [] { return std::map<std::string, double>{}; };  // 움직이는 관절이 없다
  r.lidar3d = lidar3d;
  r.engine.flies = true;  // 주행을 3D 로 (높이 층 costmap · 고도 · 옆 이동). 진실 화면의 옆 · 위아래 키는 FlyingRobot::holonomic

  return r;
}
