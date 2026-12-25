// 걷는 사람 (simulator/walker.hpp) 의 확인: 웨이포인트를 차례로 지나고, 한 바퀴를 돌고, 속도 명령이 한계 안이다. 시뮬레이터 · 엔진 없이 점 하나를 적분한다.
//   그리고 사무실 월드의 열린 문짝이 어느 seed 에서도 걷는 길 (routes.hpp) 을 막지 않는지
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "floor_pose.hpp"
#include "robots/hand_tremor.hpp"
#include "routes.hpp"
#include "srf_simulator/config/robot_config.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/robots/flying_robot.hpp"
#include "srf_simulator/world.hpp"
#include "test_framework.hpp"
#include "walker.hpp"


namespace {
double body_radius() {
  static const double radius = srf_simulator::RobotConfig::load("package://srf_simulator/robots/drone_robot.yaml", srf_simulator::with_simulator_package({})).body.radius;  // 전역으로 두면 라이브러리의 표보다 먼저 읽힐 수 있다
  return radius;
}
srf_simulator::WorldConfig world_file(const std::string& name, std::uint32_t seed) {  // configs/worlds 의 것 (로봇의 몸도 물건 하나)
  auto config = srf_simulator::WorldConfig::load(std::string(RGBD_SLAM_CONFIGS_DIR) + "/worlds/" + name + ".yaml", srf_simulator::with_simulator_package({}));
  config.seed = srf_simulator::Seed{seed};
  return config;
}
std::unique_ptr<srf_simulator::SimulatorRobot> make_body(const srf_simulator::ObjectConfig& body, const srf_simulator::RobotConfig& robot) { return std::make_unique<srf_simulator::robots::FlyingRobot>(body, robot); }
}  // namespace

SRF_TEST(walker_follows_the_office_route_twice_at_walking_pace) {
  // 두 번 돌 때까지 몸 좌표 속도를 적분 (0.01 s 걸음): 몸은 명령을 그대로 따른다고 본다
  walk::Walker walker(walk::office_route(), 0.6, true);
  double x = 0.02, y = 0.02, yaw = 0.0, t = 0.0, max_speed = 0.0, max_turn = 0.0, travelled = 0.0;
  for (; t < 1200.0 && walker.laps() < 2; t += 0.01) {
    const auto command = walker.step(x, y, yaw, t);
    max_speed = std::max(max_speed, std::hypot(command.linear.x, command.linear.y));
    max_turn = std::max(max_turn, std::abs(command.angular.z));
    const double vx = command.linear.x * std::cos(yaw) - command.linear.y * std::sin(yaw), vy = command.linear.x * std::sin(yaw) + command.linear.y * std::cos(yaw);
    x += vx * 0.01, y += vy * 0.01, yaw += command.angular.z * 0.01;
    travelled += std::hypot(vx, vy) * 0.01;
  }
  std::printf("       두 바퀴: %.0f s · %.0f m 걸었다\n", t, travelled);
  CHECK(walker.laps() >= 2);
  CHECK(max_speed < 0.9);  // 사람 걸음 안
  CHECK(max_turn < 1.6);   // 손으로 돌릴 만한 빠르기
}

SRF_TEST(walker_stops_near_the_start_after_one_lap) {
  walk::Walker once(walk::office_route(), 0.6, false);
  double x = 0.02, y = 0.02, yaw = 0.0, t = 0.0;
  for (; t < 1200.0 && !once.done(); t += 0.01) {
    const auto command = once.step(x, y, yaw, t);
    x += (command.linear.x * std::cos(yaw) - command.linear.y * std::sin(yaw)) * 0.01, y += (command.linear.x * std::sin(yaw) + command.linear.y * std::cos(yaw)) * 0.01;
    yaw += command.angular.z * 0.01;
  }
  CHECK(once.done());
  CHECK(std::hypot(x - 0.3, y - 0.3) < 1.0);
}

// 손 흔들림: 같은 seed 면 같고, 크기가 잰 값대로이며 (가만히 · 돌 때), 느리다 (장 사이에 튀지 않는다)
SRF_TEST(hand_tremor_repeats_with_the_seed_and_grows_with_turning) {
  for (const double turn : {0.0, 1.17}) {
    HandTremor a(7), b(7), c(8);
    std::array<double, 6> square{};
    double jump = 0.0, previous = 0.0;
    constexpr int kSteps = 200000;
    for (int i = 0; i < kSteps; ++i) {
      a.step(turn, 0.0, 0.01), b.step(turn, 0.0, 0.01), c.step(turn, 0.0, 0.01);
      for (std::size_t k = 0; k < 6; ++k) square[k] += a.offset[k] * a.offset[k] / kSteps;
      jump = std::max(jump, std::abs(a.offset[3] - previous)), previous = a.offset[3];
    }
    CHECK(a.offset == b.offset);
    CHECK(a.offset != c.offset);
    const double side = HandTremor::kPosition + HandTremor::kSidePerTurn * turn, angle = HandTremor::kAngle + HandTremor::kAnglePerTurn * turn;
    for (const std::size_t k : {0U, 1U}) CHECK_NEAR(side, std::sqrt(square[k]), 0.1 * side);
    for (const std::size_t k : {3U, 4U, 5U}) CHECK_NEAR(angle, std::sqrt(square[k]), 0.1 * angle);
    CHECK(jump < 0.5 * angle);
  }
}

// 월드 파일마다: 길 (routes.hpp) 의 출발 자리가 파일의 몸과 같고, 그 몸이 벽 · 물건에 막히지 않고 한 바퀴를 돈다
SRF_TEST(every_world_file_lets_its_body_walk_the_route) {
  for (const std::string name : {"office", "coworking", "maze", "classroom"})
    for (const bool wheeled : {false, true}) {
      walk::WorldRoute route;
      CHECK(walk::world_route(name, wheeled, route));
      auto config = world_file(name, 42);
      if (wheeled) config.robots.at(0).fly = srf_simulator::RobotConfig::load(std::string(RGBD_SLAM_CONFIGS_DIR) + "/robots/turtlebot_robot.yaml", srf_simulator::with_simulator_package({})).fly;
      srf_simulator::World world(config, make_body);
      auto& body = dynamic_cast<srf_simulator::robots::FlyingRobot&>(*world.find(config.robots.at(0).object));
      CHECK_NEAR(route.start.x, body.pose.x, 1e-9), CHECK_NEAR(route.start.y, body.pose.y, 1e-9), CHECK_NEAR(route.start.theta, body.pose.theta, 1e-9);
      world.step(0.01);  // 물건이 물리에 붙는다
      body.z = config.robots[0].fly->altitude;
      walk::Walker walker(route.route, wheeled ? 0.22 : route.speed, false, 0.0, wheeled ? walk::Sway{0.0, 0.0, 0.0, 0.0, 0.0} : walk::Sway{}, route.reach);
      double t = 0.0, shoved = 0.0;
      for (; t < 3000.0 && !walker.done(); t += 0.01) {
        const auto c = walker.step(body.pose.x, body.pose.y, body.pose.theta, t);
        body.set_command(c);
        const auto before = body.pose;
        body.tick(t, 0.01);
        shoved = std::max(shoved, std::hypot(body.pose.x - before.x, body.pose.y - before.y) - 0.012);  // 1.2 m/s 보다 빨리 움직였다 = 밀려났다
      }
      std::printf("       %s %s: %.0f 초, 밀려난 걸음 %.3f m\n", name.c_str(), wheeled ? "turtlebot" : "handheld", t, std::max(0.0, shoved));
      CHECK(walker.done());
    }
}

// 문짝 (이름이 /leaf 로 끝나는 물건) 과 걷는 몸 (drone, 반지름 0.16 m) 사이 여유: 손에 든 것 · 바퀴 로봇이 도는 한 바퀴의 모든 자리에서
SRF_TEST(office_doors_leave_the_route_clear_for_every_seed) {
  std::vector<std::array<double, 2>> path;
  for (const bool wheeled : {false, true}) {
    const auto route = walk::office_world_route(wheeled);
    walk::Walker walker(route.route, wheeled ? 0.22 : 0.6, false, 0.0, wheeled ? walk::Sway{0.0, 0.0, 0.0, 0.0, 0.0} : walk::Sway{}, route.reach);
    double x = route.start.x, y = route.start.y, yaw = route.start.theta, t = 0.0;
    for (; t < 3000.0 && !walker.done(); t += 0.01) {
      const auto c = walker.step(x, y, yaw, t);
      x += (c.linear.x * std::cos(yaw) - c.linear.y * std::sin(yaw)) * 0.01, y += (c.linear.x * std::sin(yaw) + c.linear.y * std::cos(yaw)) * 0.01;
      yaw += c.angular.z * 0.01;
      if (path.empty() || std::hypot(x - path.back()[0], y - path.back()[1]) > 0.01) path.push_back({x, y});
    }
    CHECK(walker.done());
  }
  double nearest = 1e9;
  int leaves = 0;
  srf_simulator::World office(world_file("office", 0), make_body);  // seed 는 문의 겉모습만 고른다: 자리와 열린 각은 파일에 있다
  office.step(0.01);  // 문짝의 물리 몸이 붙는다
  const mjModel* m = office.physics()->model();
  const mjData* d = office.physics()->data();
  for (const auto& object : office.objects()) {
    if (!object->name.ends_with("/leaf")) continue;
    ++leaves;
    for (int g = 0; g < m->ngeom; ++g) {
      if (m->geom_bodyid[g] != office.physics()->body(object->body)) continue;
      const double *at = d->geom_xpos + 3 * g, *r = d->geom_xmat + 9 * g, *half = m->geom_size + 3 * g;
      for (const auto& p : path) {  // 상자까지의 평면 거리
        const double dx = p[0] - at[0], dy = p[1] - at[1];
        const double u = std::max(0.0, std::abs(r[0] * dx + r[3] * dy) - half[0]), v = std::max(0.0, std::abs(r[1] * dx + r[4] * dy) - half[1]);
        nearest = std::min(nearest, std::hypot(u, v) - body_radius());
      }
    }
  }
  std::printf("       문짝 %d 개, 몸과 가장 가까운 틈 %.2f m\n", leaves, nearest);
  CHECK_EQ(9, leaves);
  CHECK(nearest > 0.05);
}

// 교실: 손 높이 (1.3 m) 에 걸리는 상자 (벽 · 사물함 · 책장 · 문짝) 가 어느 seed 에서도 한 바퀴를 막지 않고, 놓인 물건이 튀지 않는다
SRF_TEST(classroom_leaves_the_route_clear_and_its_objects_rest) {
  const auto route = walk::classroom_world_route(false);
  walk::Walker walker(route.route, route.speed, false, 0.0, walk::Sway{}, route.reach);
  std::vector<std::array<double, 2>> path;
  double x = route.start.x, y = route.start.y, yaw = route.start.theta, t = 0.0;
  for (; t < 300.0 && !walker.done(); t += 0.01) {
    const auto c = walker.step(x, y, yaw, t);
    x += (c.linear.x * std::cos(yaw) - c.linear.y * std::sin(yaw)) * 0.01, y += (c.linear.x * std::sin(yaw) + c.linear.y * std::cos(yaw)) * 0.01;
    yaw += c.angular.z * 0.01;
    if (path.empty() || std::hypot(x - path.back()[0], y - path.back()[1]) > 0.02) path.push_back({x, y});
  }
  CHECK(walker.done());
  double nearest = 1e9, moved = 0.0;
  for (unsigned seed = 0; seed < 12; ++seed) {
    srf_simulator::World room(world_file("classroom", seed), make_body);
    room.step(0.002);
    std::vector<std::array<double, 3>> placed;
    for (const auto& o : room.objects()) placed.push_back({o->pose.x, o->pose.y, o->z});
    for (int i = 0; i < 500; ++i) room.step(0.002);
    for (std::size_t i = 0; i < placed.size(); ++i) {
      const auto& o = *room.objects()[i];
      const double d = std::hypot(o.pose.x - placed[i][0], o.pose.y - placed[i][1]);
      if (d > moved) moved = d;
      if (d > 0.08) std::printf("       seed %u: %s (%.2f, %.2f) 가 %.2f m 움직였다\n", seed, o.kind().c_str(), placed[i][0], placed[i][1], d);
    }
    const mjModel* m = room.physics()->model();
    const mjData* d = room.physics()->data();
    for (int g = 0; g < m->ngeom; ++g) {
      const double *at = d->geom_xpos + 3 * g, *r = d->geom_xmat + 9 * g, *half = m->geom_size + 3 * g;
      if (m->geom_type[g] != mjGEOM_BOX || at[2] - half[2] > 1.4 || at[2] + half[2] < 1.25) continue;
      for (const auto& p : path) {
        const double dx = p[0] - at[0], dy = p[1] - at[1];
        const double u = std::max(0.0, std::abs(r[0] * dx + r[3] * dy) - half[0]), v = std::max(0.0, std::abs(r[1] * dx + r[4] * dy) - half[1]);
        nearest = std::min(nearest, std::hypot(u, v) - body_radius());
      }
    }
  }
  std::printf("       한 바퀴 %.0f s, 몸과 가장 가까운 틈 %.2f m, 물건이 가장 많이 움직인 거리 %.3f m\n", t, nearest, moved);
  CHECK(nearest > 0.3);
  CHECK(moved < 0.08);  // 책상 위 소품이 자리를 잡는 만큼
}

SRF_TEST(floor_pose_is_measured_from_one_depth_image_with_a_desk_and_a_wall) {
  // 높이 1.2 m · 아래로 15° · 옆으로 4° 로 든 카메라가 본 바닥 + 책상 (0.75 m) + 3 m 앞 벽을 광선으로 그린다
  constexpr double kRad = 3.14159265358979323846 / 180.0, kHeight = 1.2, kPitch = 15.0 * kRad, kRoll = 4.0 * kRad;
  constexpr int kWidth = 424, kRows = 240;
  const double tx = std::tan(45.0 * kRad), ty = std::tan(29.3 * kRad);
  std::vector<std::uint16_t> depth(kWidth * kRows, 0);
  for (int v = 0; v < kRows; ++v)
    for (int u = 0; u < kWidth; ++u) {
      const double y = -tx * (2.0 * (u + 0.5) / kWidth - 1.0), z = -ty * (2.0 * (v + 0.5) / kRows - 1.0);  // camera_link 의 광선 (x = 1)
      const double y1 = y * std::cos(kRoll) - z * std::sin(kRoll), z1 = y * std::sin(kRoll) + z * std::cos(kRoll);                // Rx(roll)
      const double wx = std::cos(kPitch) + z1 * std::sin(kPitch), wz = -std::sin(kPitch) + z1 * std::cos(kPitch);                  // Ry(pitch)
      double t = 3.0 / wx;  // 벽
      if (wz < 0.0) t = std::min(t, -kHeight / wz);  // 바닥
      if (wz < 0.0) {
        const double desk = (0.75 - kHeight) / wz;
        if (desk * wx > 0.8 && desk * wx < 1.5 && desk * y1 > 0.1 && desk * y1 < 1.2) t = std::min(t, desk);
      }
      depth[static_cast<std::size_t>(v * kWidth + u)] = static_cast<std::uint16_t>(t * 1000.0);
    }
  const auto found = rgbd_slam::measure_floor(depth, kWidth, kRows, 90.0, 58.6);
  CHECK(found.has_value());
  std::printf("       높이 %.3f m · 아래로 %.2f° · 옆으로 %.2f°\n", found->height, found->pitch / kRad, found->roll / kRad);
  CHECK(std::abs(found->height - kHeight) < 0.02);
  CHECK(std::abs(found->pitch - kPitch) < 0.01);
  CHECK(std::abs(found->roll - kRoll) < 0.01);
  CHECK(!rgbd_slam::measure_floor(std::vector<std::uint16_t>(kWidth * kRows, 1500), kWidth, kRows, 90.0, 58.6));  // 맨벽만 보이면 바닥이 없다
}
