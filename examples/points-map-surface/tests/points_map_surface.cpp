// points · map_surface: 재구성 노드와 cartographer 를 한 Context 에 띄우고, 만든 세계 (4 m 방 + 라이다 평면 아래의 낮은 턱) 의
// 스캔 · 뎁스 클라우드 · TF 를 흘려 본다.
//   재구성 노드: 받은 클라우드를 points (센서 좌표) 로, 쌓은 표면을 map_surface (map 좌표) 로 낸다
//   cartographer: 스캔 + points 를 섞는다 — 라이다가 못 보는 낮은 턱이 2D 지도에 들어가고 (바닥 점은 안 들어간다),
//                 바퀴가 미끄러진 만큼 (odom 이 4 cm 앞서감) map → odom 으로 되돌린다
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_engine/cloud_io.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_tf/tf_topics.hpp"
#include "test_framework.hpp"

namespace {
using namespace srf_engine;

constexpr double kWall = 2.025;       // 방: x · y = ±2.025 m (지도 칸 가운데)
constexpr double kCameraX = 0.1, kCameraZ = 0.4;  // base_footprint 기준 카메라
constexpr double kCurbX = 1.725;      // 낮은 턱의 앞면 (y ±0.2, 높이 0.06 ~ 0.14 — 라이다 0.17 m 평면 아래)

msgs::TransformStamped tf(const std::string& parent, const std::string& child, double stamp, double x, double z = 0.0, msgs::Quaternion rotation = {}) {
  msgs::TransformStamped t;
  t.header = {stamp, parent};
  t.child_frame_id = child;
  t.transform.translation = {x, 0.0, z};
  t.transform.rotation = rotation;
  return t;
}

// 로봇이 (x, 0) 에서 정면 (yaw 0) 을 볼 때 방 벽까지의 360° 스캔
msgs::LaserScan scan_at(double x, double stamp) {
  msgs::LaserScan scan;
  scan.header = {stamp, "base_scan"};
  scan.angle_min = 0.0;
  scan.angle_increment = 2.0 * std::numbers::pi / 360.0;
  scan.range_min = 0.1;
  scan.range_max = 8.0;
  for (int i = 0; i < 360; ++i) {
    const double a = scan.angle_min + i * scan.angle_increment, c = std::cos(a), s = std::sin(a);
    double range = 1e9;
    if (c > 1e-9) range = std::min(range, (kWall - x) / c);
    if (c < -1e-9) range = std::min(range, (-kWall - x) / c);
    if (std::abs(s) > 1e-9) range = std::min(range, kWall / std::abs(s));
    scan.ranges.push_back(static_cast<float>(range));
  }
  return scan;
}

// 카메라가 보는 것 (광학 좌표: z 앞 · x 오른쪽 · y 아래 — 재구성은 이 꼴의 클라우드를 받는다): 턱의 앞면과 그 앞 바닥 (x 1.0 ~ 1.5)
msgs::PointCloud2 cloud_at(double x, double stamp) {
  std::vector<std::array<float, 3>> points;
  const auto add = [&](double wx, double wy, double wz) {
    points.push_back({static_cast<float>(-wy), static_cast<float>(kCameraZ - wz), static_cast<float>(wx - x - kCameraX)});
  };
  for (double wz = 0.06; wz <= 0.1401; wz += 0.005)
    for (double wy = -0.2; wy <= 0.2001; wy += 0.005) add(kCurbX, wy, wz);
  for (double wx = 1.0; wx <= 1.5001; wx += 0.01)
    for (double wy = -0.2; wy <= 0.2001; wy += 0.01) add(wx, wy, 0.0);
  return make_cloud(points, {}, "camera_optical", stamp);
}

int cell_value(const msgs::OccupancyGrid& map, double x, double y) {
  const int i = static_cast<int>(std::floor((x - map.info.origin.position.x) / map.info.resolution));
  const int j = static_cast<int>(std::floor((y - map.info.origin.position.y) / map.info.resolution));
  if (i < 0 || j < 0 || i >= static_cast<int>(map.info.width) || j >= static_cast<int>(map.info.height)) return -1;
  return map.data[static_cast<std::size_t>(j) * map.info.width + static_cast<std::size_t>(i)];
}

struct Seen {
  std::optional<msgs::PointCloud2> points, surface;
  std::optional<msgs::OccupancyGrid> map;
  std::size_t sent_points = 0;
  bool localized = false;
  srf_cartographer::Pose2 map_to_odom{};
};

// 5 s 를 돌린다: 0.1 m/s 로 4 s 가고 1 s 는 선다. 3 s 부터 바퀴가 헛돌아 odom 이 kSlip 앞서 있다. with_scan false = 라이다가 없는 로봇
constexpr double kSlip = 0.04;
Seen run(bool with_scan) {
  Seen seen_out;
  auto& points = seen_out.points;
  auto& surface = seen_out.surface;
  auto& map = seen_out.map;
  auto& sent_points = seen_out.sent_points;
  auto clock = std::make_shared<SimulatedTimeSource>(100.0);
  Context::Options options;
  options.time_source = clock;
  Context context(options);
  srf_point_cloud_reconstruction::PointCloudReconstructionNode reconstruction(context, "point_cloud_reconstruction", {{"device", std::string("cpu")}});
  srf_cartographer::CartographerNode cartographer(context, "cartographer_node", {{"mode", std::string("mapping")}});
  Node world(context, "world");
  srf_tf::TransformBroadcaster odom(world);
  srf_tf::StaticTransformBroadcaster mount(world);
  mount.send_transform({tf("base_footprint", "base_scan", 0.0, 0.0, 0.17), tf("base_footprint", "camera_optical", 0.0, kCameraX, kCameraZ, math::from_rpy(-math::kPi / 2, 0.0, -math::kPi / 2))});

  std::mutex mutex;  // points · map_surface 는 재구성 노드의 일하는 스레드에서 온다
  auto points_sub = world.subscribe<msgs::PointCloud2>(
      POINTS_TOPIC_NAME, [&](const msgs::PointCloud2& m) { std::lock_guard<std::mutex> lock(mutex); points = m; }, QOS_SENSOR_DATA);
  auto surface_sub = world.subscribe<msgs::PointCloud2>(
      MAP_SURFACE_TOPIC_NAME, [&](const msgs::PointCloud2& m) { std::lock_guard<std::mutex> lock(mutex); surface = m; }, QOS_SENSOR_DATA);
  auto map_sub = world.subscribe<msgs::OccupancyGrid>(
      "map", [&](const msgs::OccupancyGrid& m) { std::lock_guard<std::mutex> lock(mutex); map = m; }, QOS_LATCHED);

  for (int step = 0; step < 250; ++step) {  // 5 s: 0.1 m/s 로 4 s 가고 1 s 는 선다 (20 ms 걸음)
    clock->advance(0.02);
    const double now = clock->now(), t = step * 0.02;
    const double x = 0.1 * std::min(t, 4.0);
    odom.send_transform(tf("odom", "base_footprint", now, x + (t > 3.0 ? kSlip : 0.0)));
    if (with_scan && step % 5 == 0) world.publish("scan", scan_at(x, now));
    if (step % 10 == 0 && step >= 5) {  // 클라우드는 찍힌 지 60 ms 뒤에 온다 (그때의 로봇 자리에서 본 것)
      const double seen = now - 0.06, seen_x = 0.1 * std::min(t - 0.06, 4.0);
      auto cloud = cloud_at(seen_x, seen);
      sent_points = cloud.width;
      const auto before = reconstruction.stats().clouds;
      world.publish("camera/depth/color/points", std::move(cloud), QOS_SENSOR_DATA);
      // 재구성은 자기 스레드에서 쌓는다: 이 장이 끝나길 기다린다 (위치를 아직 모르는 처음 몇 장은 건너뛴다 → 0.3 s 만)
      for (int wait = 0; wait < 300 && reconstruction.stats().clouds == before; ++wait) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  std::lock_guard<std::mutex> lock(mutex);
  seen_out.localized = cartographer.localized();
  seen_out.map_to_odom = cartographer.map_to_odom();
  return seen_out;
}
}  // namespace

SRF_TEST(scan_and_points_build_the_map_and_hold_the_pose) {
  const Seen seen = run(true);
  const auto& points = seen.points;
  const auto& surface = seen.surface;
  const auto& map = seen.map;
  // 재구성 노드 → points: 받은 장 그대로 (몸 모양이 없어 다 남는다), 센서 좌표
  CHECK(points.has_value());
  if (points) {
    CHECK_EQ(std::string("camera_optical"), points->header.frame_id);
    CHECK_EQ(seen.sent_points, static_cast<std::size_t>(points->width));
  }
  // 재구성 노드 → map_surface: map 좌표에 턱의 앞면이 있다
  CHECK(surface.has_value());
  if (surface) {
    CHECK_EQ(std::string("map"), surface->header.frame_id);
    std::vector<std::array<float, 3>> p;
    std::vector<std::array<std::uint8_t, 3>> c;
    CHECK(read_cloud(*surface, p, c));
    std::size_t curb = 0;
    for (const auto& q : p) curb += std::abs(q[0] - kCurbX) < 0.03 && std::abs(q[1]) < 0.25 && q[2] > 0.04 && q[2] < 0.16;
    CHECK(curb > 100);
  }
  // cartographer → map: 라이다가 위로 지나가는 턱이 막힌 칸으로, 그 앞 바닥 (클라우드의 바닥 점) 은 빈 칸으로
  CHECK(map.has_value());
  if (map) {
    CHECK(cell_value(*map, kCurbX, 0.0) >= 65);
    const int floor = cell_value(*map, 1.25, 0.0);
    CHECK(floor >= 0 && floor < 50);
    CHECK(cell_value(*map, kWall, 0.5) >= 65);  // 벽 (라이다)
  }
  // 위치: odom 이 4 cm 앞서간 만큼 map → odom 이 되돌린다
  CHECK(seen.localized);
  CHECK_NEAR(-kSlip, seen.map_to_odom[0], 0.02);
  CHECK_NEAR(0.0, seen.map_to_odom[1], 0.02);
}

SRF_TEST(points_alone_build_the_map_and_hold_the_pose_across_the_curb) {
  // 라이다가 없다: 클라우드만으로 지도를 만들고 위치를 잡는다. 보이는 것이 턱의 앞면 하나라 그 면에 수직인 방향 (x) 만 잡힌다
  const Seen seen = run(false);
  CHECK(seen.map.has_value());
  if (seen.map) CHECK(cell_value(*seen.map, kCurbX, 0.0) >= 65);
  CHECK(seen.localized);
  CHECK_NEAR(-kSlip, seen.map_to_odom[0], 0.02);
}
