// 로봇 몸 모양: 모델의 충돌 모양이 모두 footprint 안에 든다. 모델이 바뀌면 footprint 도 따라 바뀐다
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>

#include "robot_body.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_nav/costmap/costmap.hpp"
#include "test_framework.hpp"

namespace {
srf_engine::UrdfRobot robot() {
  std::ifstream in(RL_RECYCLING_URDF, std::ios::binary);
  return srf_engine::parse_urdf(std::string(std::istreambuf_iterator<char>(in), {}));
}
const std::array<double, 4> kCruise{-0.0001, -0.7636, -0.0893, 1.3569};
}  // namespace

SRF_TEST(robot_footprint_holds_every_collision_shape) {
  using namespace rl_recycling;
  const auto model = robot();
  const auto packages = srf_engine::AppConfig::load(RL_RECYCLING_APP_CONFIG).packages();
  // 앱이 쓰는 것 (configs/poses/manipulator.json 의 cruise 로)
  srf_engine::Context::Options options;
  options.name = "body_test";
  options.packages = packages;
  srf_engine::Context context(options);
  const auto body = robot_footprint(context, RL_RECYCLING_URDF);
  // costmap 이 읽는 글자로 바꿔도 (0.1 mm 반올림) 같은 몸이다
  const auto text = srf_nav::make_footprint_from_string(footprint_string(body));
  CHECK(text.has_value());
  std::string warnings;
  const auto shapes = srf_tf::body_shapes(model, packages, warnings);
  CHECK_EQ(std::string(), warnings);
  std::size_t collisions = 0;
  for (const auto& link : model.links) collisions += link.collisions.size();
  CHECK_EQ(collisions, shapes.size());  // 하나도 빠뜨리지 않는다
  for (const double grip : {-0.010, 0.0, 0.019}) {
    const auto poses = link_poses(model, {{"joint1", kCruise[0]}, {"joint2", kCruise[1]}, {"joint3", kCruise[2]}, {"joint4", kCruise[3]},
                                          {"gripper_left_joint", grip}, {"gripper_right_joint", grip}});
    for (const auto& shape : shapes)
      for (const auto& p : shape_corners(shape, poses.at(shape.link))) {
        const double d = std::max(std::hypot(p.x, p.y), 1e-9), in = (d - 2e-4) / d;  // 0.2 mm 안쪽
        CHECK(inside_footprint(*text, p.x * in, p.y * in));
      }
  }
  // 손으로 아는 값과: 바퀴 바깥 ±0.153 (중심 0.144 + 반 두께 0.009), 차체 뒤 0.197. 옛 상자 (옆 0.133) 는 바퀴를 빠뜨렸다
  double front = 0.0, back = 0.0, side = 0.0;
  for (const auto& p : body) front = std::max(front, p.x), back = std::min(back, p.x), side = std::max(side, p.y);
  CHECK_NEAR(0.153, side, 5e-4);
  CHECK_NEAR(-0.197, back, 3e-3);  // link3 메시는 외곽 상자로 놓아 2 mm 더 나온다
  CHECK_NEAR(0.0855, front, 5e-4);
}

SRF_TEST(robot_footprint_grows_while_carrying) {
  using namespace rl_recycling;
  const auto body = robot_footprint(robot(), srf_engine::AppConfig::load(RL_RECYCLING_APP_CONFIG).packages(), kCruise);
  const auto held = carrying_footprint(body);
  for (const auto& p : body) CHECK(inside_footprint(held, p.x, p.y));
  CHECK(inside_footprint(held, 0.166, 0.044) && inside_footprint(held, 0.166, -0.044) && !inside_footprint(held, 0.168, 0.0));
  // 충돌 감시의 정지 · 감속 다각형도 같이 커진다: 앞 끝 + 6 · 20 cm
  CHECK_NEAR(0.1455, stop_polygon(body)[0], 1e-3);
  CHECK_NEAR(0.227, stop_polygon(held)[0], 1e-6);
  CHECK_NEAR(0.367, slow_polygon(held)[0], 1e-6);
  CHECK_NEAR(0.163, stop_polygon(held)[1], 1e-3);
  const auto box = body_box(body, 0.01);  // 라이다가 거르는 제 몸
  CHECK_NEAR(-0.207, box[0], 3e-3);  // link3 메시가 외곽 상자라 2 mm 더 나온다
  CHECK_NEAR(0.0955, box[1], 1e-3);
  CHECK_NEAR(0.163, box[3], 1e-3);
  // 몸은 다 들어가고, 몸 밖은 많이 지우지 않는다: 변에서 1 cm, 네 귀퉁이 (몸은 깎여 있다) 에서 5 cm 안. 넘으면 바로 옆의 상자를 costmap 이 잊는다
  for (const auto& p : body) CHECK(p.x >= box[0] && p.x <= box[1] && p.y >= box[2] && p.y <= box[3]);
  for (const double x : {box[0], box[1]})
    for (const double y : {box[2], box[3]}) {
      double gap = 1.0;  // 이 귀퉁이에서 몸 다각형까지
      for (std::size_t i = 0; i < body.size(); ++i)
        for (double s = 0.0; s <= 1.0; s += 0.01) {
          const auto &a = body[i], &b = body[(i + 1) % body.size()];
          gap = std::min(gap, std::hypot(a.x + s * (b.x - a.x) - x, a.y + s * (b.y - a.y) - y));
        }
      CHECK(gap < 0.05);
    }
  CHECK_NEAR(0.238, farthest(body), 1e-3);
  CHECK_NEAR(-0.024, link_poses(robot(), {}).at("base_scan").translation.x, 1e-6);
}

SRF_TEST(robot_footprint_touches_only_new_cells) {
  using namespace rl_recycling;
  const auto body = robot_footprint(robot(), srf_engine::AppConfig::load(RL_RECYCLING_APP_CONFIG).packages(), kCruise);
  const std::vector<srf_engine::msgs::Point> behind{{-0.24, 0.10, 0.0}}, beside{{0.0, 0.21, 0.0}}, inside{{-0.19, 0.0, 0.0}};
  CHECK(!touches_more(body, behind, -0.01, 0.0, 0.025));  // 칸 앞면까지 1.8 cm
  CHECK(touches_more(body, behind, -0.03, 0.0, 0.025));
  CHECK(!touches_more(body, behind, 0.05, 0.0, 0.025));
  CHECK(!touches_more(body, inside, -0.03, 0.0, 0.025));  // 이미 닿았다: 붙들지 않는다
  CHECK(!touches_more(body, beside, -0.03, 0.0, 0.025));
  CHECK(touches_more(body, beside, 0.0, -0.9, 0.025));    // 돌면 뒤 모서리가 옆을 쓴다
}

SRF_TEST(room_shift_goes_to_the_nearest_place_to_turn) {
  using namespace rl_recycling;
  using Points = std::vector<srf_engine::msgs::Point>;
  const auto body = robot_footprint(robot(), srf_engine::AppConfig::load(RL_RECYCLING_APP_CONFIG).packages(), kCruise);
  const double need = farthest(body) + 0.03;
  const auto shift = [&](const Points& cells) { return room_shift(body, cells, 0.20, need, 0.025); };
  CHECK(shift({{0.5, 0.0, 0.0}}) == 0.0);                    // 넉넉하다
  CHECK(shift({{-0.24, 0.10, 0.0}}) > 0.03);                 // 뒤 상자: 앞으로
  CHECK(shift({{0.20, 0.05, 0.0}}) < -0.03);                 // 앞 상자: 뒤로
  CHECK(shift({{0.20, 0.0, 0.0}, {-0.24, 0.0, 0.0}}) == 0.0);  // 앞뒤로 끼었다: 갈 곳이 없다
  const double squeezed = shift({{-0.24, 0.0, 0.0}, {0.30, 0.0, 0.0}});  // 앞에 자리가 조금: 닿기 전까지만
  CHECK(squeezed > 0.0 && squeezed < 0.19);
}

SRF_TEST(robot_footprint_follows_the_model) {
  using namespace rl_recycling;
  auto model = robot();
  const auto packages = srf_engine::AppConfig::load(RL_RECYCLING_APP_CONFIG).packages();
  srf_engine::UrdfVisual wide;  // 옆으로 튀어나온 부품을 달면
  wide.geometry.type = srf_engine::UrdfGeometryType::Box;
  wide.geometry.size = {0.02, 0.50, 0.02};
  for (auto& link : model.links)
    if (link.name == "base_link") link.collisions.push_back(wide);
  const auto body = robot_footprint(model, packages, kCruise);
  CHECK(inside_footprint(body, 0.0, 0.245));
  CHECK(!inside_footprint(body, 0.0, 0.26));
  // 메시를 못 찾으면 작은 몸을 내지 않고 멈춘다
  bool threw = false;
  try {
    (void)robot_footprint(model, {}, kCruise);
  } catch (const std::runtime_error&) {
    threw = true;
  }
  CHECK(threw);
}
