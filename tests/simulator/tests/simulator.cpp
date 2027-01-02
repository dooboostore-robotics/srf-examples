// ctest: scenarios.hpp 의 시나리오를 창 없이 빠르게 (시계를 돌려 가며) 돌려 판정한다. 로봇 · 센서 하나의 단위 시험은 libs/srf-simulator/tests.
#include <cstdio>

#include "scenarios.hpp"
#include "test_framework.hpp"

SRF_TEST(simulator_scenarios_pass_headless) {
  constexpr double kDt = 0.01;
  for (const auto& scene : scenario::all()) {
    const auto owner = scenario::new_world(scene);
    auto& world = *owner;
    auto* robot = scenario::robot_of(world);
    CHECK(robot != nullptr);
    if (robot == nullptr) continue;
    for (int step = 0; step * kDt < scene.seconds; ++step) {
      scene.drive(*robot, step * kDt);
      world.step(kDt);
    }
    const std::string why = scene.verdict(*robot);
    std::printf("[scenario] %-16s %s%s\n", scene.name.c_str(), why.empty() ? "ok" : "FAIL — ", why.c_str());
    CHECK(why.empty());
  }
}

// 생성해 둔 URDF (artifacts/urdf/mobile_manipulator.urdf, 작업 쪽 로봇 설명) 가 srf_engine::parse_urdf 로 읽히고,
//   관절 이름이 로봇의 joint_states 와 같으며, URDF 로 계산한 카메라 광학 프레임이 지금 시뮬레이터 몸 (진실) 과 같은지 본다.
//   URDF 를 진실과 다르게 고치면 (일부러 괴리를 만들면) 이 시험이 그 차이를 숫자로 알려 준다.
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>

#include "robots/mobile_manipulator/mobile_manipulator.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/urdf.hpp"

SRF_TEST(mobile_manipulator_urdf_matches_body) {
  std::ifstream file(std::string(SRF_SCENARIO_URDF_DIR) + "/mobile_manipulator.urdf");
  CHECK(file.good());
  std::stringstream text;
  text << file.rdbuf();
  const srf_engine::UrdfRobot urdf = srf_engine::parse_urdf(text.str());

  srf_simulator::World world;
  world.enable_physics();
  auto* robot = static_cast<scenario::MobileManipulator*>(world.add(std::make_unique<scenario::MobileManipulator>(srf_simulator::RobotConfig::load(std::string(SRF_SCENARIO_CONFIGS_DIR) + "/simulator/robots/mobile_manipulator.yaml", srf_simulator::with_simulator_package({}))), srf_engine::msgs::Pose2D{1.0, -2.0, 0.6}));
  for (int i = 0; i < 300; ++i) world.step(0.01);

  const auto states = robot->joint_states();
  std::map<std::string, double> q;
  for (std::size_t i = 0; i < states.name.size(); ++i) q[states.name[i]] = states.position[i];
  int movable = 0;
  for (const auto& joint : urdf.joints) {
    if (!joint.movable()) continue;
    ++movable;
    CHECK(q.count(joint.name) == 1);  // URDF 의 움직이는 관절마다 joint_states 값이 있다
  }
  CHECK(movable == static_cast<int>(states.name.size()));

  // base_link → 카메라 광학 프레임 (URDF 정기구학): 자식에서 뿌리로 올라가며 관절마다 origin · 회전 (또는 미끄럼) 을 쌓는다
  const auto chain = [&](const std::string& frame) {
    srf_engine::msgs::Transform t{{0, 0, 0}, {0, 0, 0, 1}};
    std::string link = frame;
    while (link != "base_link") {
      const srf_engine::UrdfJoint* joint = nullptr;
      for (const auto& j : urdf.joints) {
        if (j.child == link) joint = &j;
      }
      if (joint == nullptr) break;
      srf_engine::msgs::Transform local{{joint->xyz[0], joint->xyz[1], joint->xyz[2]}, srf_engine::math::from_rpy(joint->rpy[0], joint->rpy[1], joint->rpy[2])};
      const srf_engine::msgs::Vector3 axis{joint->axis[0], joint->axis[1], joint->axis[2]};
      const double value = joint->movable() ? q[joint->name] : 0.0;
      srf_engine::msgs::Transform motion{{0, 0, 0}, {0, 0, 0, 1}};
      if (joint->type == "prismatic") motion.translation = {axis.x * value, axis.y * value, axis.z * value};
      else if (joint->movable()) motion.rotation = srf_engine::math::from_axis_angle(axis, value);
      t = srf_engine::math::compose(srf_engine::math::compose(local, motion), t);
      link = joint->parent;
    }
    return t;
  };
  // 진실의 base_link 자세: 바닥에 평평하다고 보고 (upright ≈ 1) 높이 · 방향만
  CHECK(robot->upright() > 0.99);
  const srf_engine::msgs::Transform base{{robot->pose.x, robot->pose.y, robot->base_height()}, srf_engine::math::from_yaw(robot->pose.theta)};
  for (const auto cam : {scenario::Camera::Main, scenario::Camera::Left, scenario::Camera::Right}) {
    const std::string frame = scenario::MobileManipulator::arm_prefix(cam) + "camera_optical_frame";
    const auto from_urdf = srf_engine::math::compose(base, chain(frame));
    const auto truth = robot->camera_optical_pose(cam);
    const double dx = from_urdf.translation.x - truth.translation.x, dy = from_urdf.translation.y - truth.translation.y,
                 dz = from_urdf.translation.z - truth.translation.z;
    const auto rel = srf_engine::math::multiply(srf_engine::math::conjugate(truth.rotation), from_urdf.rotation);
    const double angle = 2.0 * std::acos(std::min(1.0, std::fabs(rel.w)));
    std::printf("[urdf] %-28s 위치 차 %.4f m · 방향 차 %.2f°\n", frame.c_str(), std::sqrt(dx * dx + dy * dy + dz * dz), angle * 57.2958);
    CHECK(std::sqrt(dx * dx + dy * dy + dz * dz) < 0.01);  // 바닥이 조금 기우는 것 (upright) 만큼의 여유
    CHECK(angle < 0.02);
  }
}

// 사무실 물건은 처음부터 가만히 있어야 한다: 로봇 없이 사무실을 돌려, 떠 있는 물건 (가구 · 소품) 이
//   처음 1 초에 얼마나 움직이는지 (놓인 자리가 겹치거나 떠 있으면 튄다) 와 그 뒤 2 초 동안 계속 떠는지 (물리 설정 문제) 를 잰다
#include <algorithm>

SRF_TEST(coworking_objects_rest_still) {
  const auto owner = scenario::library_world("coworking");
  auto& world = *owner;
  struct Sample {
    double x, y, z, yaw;
  };
  const auto sample = [&] {
    std::vector<Sample> out;
    for (const auto& object : world.objects()) out.push_back({object->pose.x, object->pose.y, object->z, object->pose.theta});
    return out;
  };
  const auto worst = [&](const std::vector<Sample>& a, const std::vector<Sample>& b, const char* label) {
    double max_move = 0.0;
    std::vector<std::pair<double, std::size_t>> moves;
    for (std::size_t i = 0; i < a.size() && i < b.size(); ++i) {
      if (world.objects()[i]->is_static) continue;
      const double d = std::sqrt(std::pow(a[i].x - b[i].x, 2) + std::pow(a[i].y - b[i].y, 2) + std::pow(a[i].z - b[i].z, 2));
      moves.emplace_back(d, i);
      max_move = std::max(max_move, d);
    }
    std::sort(moves.rbegin(), moves.rend());
    for (std::size_t k = 0; k < std::min<std::size_t>(5, moves.size()); ++k) {
      const auto& object = *world.objects()[moves[k].second];
      std::printf("[rest] %s #%zu %-32s %.4f m (z %.3f → %.3f)\n", label, moves[k].second, object.kind().c_str(), moves[k].first, a[moves[k].second].z,
                  b[moves[k].second].z);
    }
    return max_move;
  };
  world.step(0.002);  // 첫 tick: 물리 몸을 붙인다
  const auto start = sample();
  for (int i = 0; i < 500; ++i) world.step(0.002);
  const auto settled = sample();
  for (int i = 0; i < 1000; ++i) world.step(0.002);
  const auto later = sample();
  const double first = worst(start, settled, "0→1s");
  const double after = worst(settled, later, "1→3s");
  CHECK(first < 0.02);  // 놓인 자리에서 2 cm 넘게 튀지 않는다
  CHECK(after < 0.002); // 가라앉은 뒤에는 2 mm 넘게 움직이지 않는다 (떨림 없음)
}

// 화면에서 끌어 다른 물건과 겹치는 자리로 옮기면 가지 않는다 (튀어 오르지 않는다): 의자를 책상 다리 판 자리로 옮겨 본다
SRF_TEST(dragging_into_furniture_does_not_launch) {
  const auto owner = scenario::library_world("coworking");
  auto& world = *owner;
  for (int i = 0; i < 500; ++i) world.step(0.002);
  srf_simulator::WorldObject* chair = nullptr;
  srf_simulator::WorldObject* desk = nullptr;
  for (const auto& object : world.objects()) {
    if (!chair && object->kind() == "office_chair") chair = object.get();
    if (!desk && object->kind() == "desk") desk = object.get();
  }
  CHECK(chair != nullptr && desk != nullptr);
  if (!chair || !desk) return;
  const auto before = chair->pose;
  chair->move_to(desk->pose, chair->z);  // 책상 한가운데 (다리 판 · 서랍장과 겹친다)
  double highest = 0.0;
  for (int i = 0; i < 500; ++i) {
    world.step(0.002);
    highest = std::max({highest, chair->z, desk->z});
  }
  std::printf("[drag] 의자 자리 (%.2f, %.2f) → (%.2f, %.2f) · 가장 높이 뜬 높이 %.3f m\n", before.x, before.y, chair->pose.x, chair->pose.y, highest);
  CHECK(highest < 0.05);
}
