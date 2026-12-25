// data_make <config.yaml> [dataset.cpp 의 인자…]: 배경 · 잡동사니를 흔들며 dataset.cpp 를 돌린다 (흔드는 값 = 설정의 scene).
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <random>

#include "shaken/world/recycling_world.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_simulator/render/textures.hpp"

int dataset_main(int argc, char** argv);

namespace rl_recycling::sim {
namespace {

using namespace srf_simulator::render;

srf_engine::Json scene_config;

struct Dice {
  std::mt19937 rng;
  double range(double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); }
  double range(const srf_engine::Json& pair) { return range(pair.as_array().at(0).as_double(), pair.as_array().at(1).as_double()); }
  bool chance(const srf_engine::Json& p) { return range(0.0, 1.0) < p.as_double(); }
  Color color() { return {static_cast<float>(range(0.05, 1.0)), static_cast<float>(range(0.05, 1.0)), static_cast<float>(range(0.05, 1.0))}; }
  std::shared_ptr<const Texture> texture() {
    const auto& names = scene_config["textures"].as_array();
    return srf_simulator::textures::get(std::string(DATA_MAKE_TEXTURES) + "/" + names[rng() % names.size()].as_string());
  }
};

void retexture(Material& m, Dice& dice) {
  m.texture = dice.texture();
  m.normal_map = m.rough_map = nullptr;
  const auto shade = static_cast<float>(dice.range(0.4, 1.1));
  m.color = {shade, shade, shade};
  m.uv_scale.fill(static_cast<float>(1.0 / dice.range(0.3, 1.5)));  // 그림 한 장이 0.3~1.5 m
}

}  // namespace

void ShakenWorld::randomize(const SceneConfig& config) {
  world_ = std::make_unique<RecyclingWorld>();
  world_->randomize(config);
  seed_ = config.seed;
  Dice press{std::mt19937(seed_ ^ 0xd2e7U)};
  for (const auto* i : world_->items()) {  // 가벼운 눌림 (soft): 시뮬레이터는 물품 번호로 모양을 정해, 장면마다 새 세상이면 2 · 4 · 6 · 7 번이 늘 똑같이 눌린다. 식은 그대로 두고 장면의 씨로 다시 뽑는다
    if (!i->soft() || i->variant.find("crushed") != std::string::npos) continue;
    auto& item = const_cast<RecyclableItem&>(*i);
    item.dent.fill(0.0);
    if (press.range(0.0, 1.0) < 0.3) {
      const double phi = press.range(0.0, 6.2832), cx = std::cos(phi), cy = std::sin(phi);
      const double most = (item.category == Category::Can ? 0.08 : 0.15) * item.diameter / 2 * 0.9;  // recycling_world.cpp soft_spec 의 1 - core
      for (int k = 0; k < 2; ++k) {
        const double amount = most * press.range(0.3, 1.0);
        for (int n = k; n < 8; n += 2) {
          const double along = ((n & 4 ? cx : -cx) + (n & 2 ? cy : -cy)) / std::sqrt(2.0);
          item.dent[static_cast<std::size_t>(n * 3)] = -along * cx * amount;
          item.dent[static_cast<std::size_t>(n * 3 + 1)] = -along * cy * amount;
        }
      }
    }
    item.squash = item.dent;
  }
  clutter_.clear();
  Dice dice{std::mt19937(seed_ ^ 0x5eedU)};
  const auto& c = scene_config["clutter"];
  const auto items = world_->items();
  const auto& area = world_->layout().work_area;
  const int count = static_cast<int>(dice.range(c["count"].as_array().at(0).as_double(), c["count"].as_array().at(1).as_double() + 1.0));
  for (int i = 0; i < count; ++i) {
    const double size = dice.range(c["size"]), height = dice.range(c["size"]), around = dice.range(0.0, 6.2832);
    double x = dice.range(area.min_x, area.max_x), y = dice.range(area.min_y, area.max_y);
    if (!items.empty() && dice.chance(c["near_item"])) {  // 물품 옆: 보는 방향에 따라 앞을 가린다
      const auto& item = *items[dice.rng() % items.size()];
      const double away = item.radius + size * 0.75 + dice.range(c["gap"]);
      x = item.pose.x + away * std::cos(around), y = item.pose.y + away * std::sin(around);
    }
    bool clear = true;  // 물품을 뚫지 않는다
    for (const auto* item : items) clear = clear && std::hypot(item->pose.x - x, item->pose.y - y) > item->radius + size * 0.75;
    if (!clear) continue;
    Instance thing;
    double z = height / 2;
    switch (dice.rng() % 4) {
      case 0: thing.mesh = make_box(size, dice.range(0.3, 1.0) * size, height); break;
      case 1: thing.mesh = make_cylinder(size / 2, height); break;
      case 2: thing.mesh = make_lumpy_sphere(size / 2, 0.25, dice.rng()), z = size / 2; break;  // 구겨진 종이
      default: thing.mesh = make_quad(size, dice.range(0.2, 1.0) * size), z = 0.002; break;     // 바닥의 종잇조각 · 테이프
    }
    thing.pose = Pose::translation(x, y, z) * Pose::yaw(around * 3.0);
    thing.material = solid(dice.color(), static_cast<float>(dice.range(0.0, 0.5)));
    if (dice.chance(c["textured"])) thing.material.texture = dice.texture();
    clutter_.push_back(std::move(thing));
  }
}

void ShakenWorld::add_render_instances(std::vector<Instance>& out) const {
  const std::size_t from = out.size();
  world_->add_render_instances(out);
  Dice dice{std::mt19937(seed_ ^ 0xf100U)};
  const bool floor = dice.chance(scene_config["floor"]), wall = dice.chance(scene_config["wall"]);
  Material floor_material, wall_material;
  retexture(floor_material, dice);
  retexture(wall_material, dice);
  for (std::size_t i = from; i < out.size(); ++i) {
    if (out[i].id >= 0 || out[i].material.blend == Blend::Multiply) continue;  // 물품 · 접촉 그림자 판
    if (floor && out[i].mesh->radius > 2.0) out[i].material = floor_material;                                              // 카펫 (3.4 x 3.0 m)
    else if (wall && out[i].mesh->radius > 0.19 && out[i].mesh->radius < 1.0 && out[i].pose.t.z < 0.2) out[i].material = wall_material;  // 벽판 (수거함 판은 0.15 m 보다 작다)
  }
  out.insert(out.end(), clutter_.begin(), clutter_.end());
}

double ShakenWorld::share(const char* name) { return scene_config[name].as_double(0.0); }

double ShakenWorld::hold(int id, const Pose& hand, std::mt19937& rng) {
  constexpr double kPi = 3.14159265358979323846;
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const auto items = world_->items();
  auto& item = const_cast<RecyclableItem&>(**std::find_if(items.begin(), items.end(), [&](const auto* i) { return i->id == id; }));  // 물리 없이 그림만 옮긴다
  // 바닥에 놓인 것을 미션처럼 50~66 도로 내려가 쥔 순간: 손끝 (원점) 에서 본 물품의 자리. 그 뒤로는 손에 붙어 다닌다
  const Pose grasp = Pose::axis_angle({0, 1, 0}, 0.87 + u(rng) * 0.28);
  Pose rest = Pose::translation((u(rng) - 0.5) * (item.lying ? 0.05 : 0.02), 0.0, item.height / 2 - (item.lying ? u(rng) * 0.02 : 0.05 + u(rng) * (item.category == Category::Pet ? 0.07 : 0.03)));  // 선 페트는 미션이 더 위를 쥔다
  if (item.lying) {
    rest = rest * Pose::yaw((u(rng) - 0.5) * 0.2 + (u(rng) < 0.5 ? kPi : 0.0)) * Pose::axis_angle({0, 1, 0}, kPi / 2) * Pose::axis_angle({0, 0, 1}, item.lay_roll);
  } else {  // 종이팩은 면을 쥔다
    rest = rest * Pose::yaw(item.category == Category::Paper ? static_cast<int>(u(rng) * 4.0) * kPi / 2 + (u(rng) - 0.5) * 0.2 : u(rng) * 2 * kPi);
  }
  Pose in_hand = grasp.inverse() * rest;
  double lo = 1.0, hi = -1.0;  // shortcut: 손가락 사이의 폭 = 물품 전체의 폭. 허리가 잘록한 것은 몇 mm 떠 보인다, 눈에 띄면 손가락이 닿는 높이에서만 잰다
  for (const auto& part : item.parts) {
    const Pose at = in_hand * Pose::translation(0, 0, -item.length / 2) * part.offset;
    for (const auto& triangle : part.mesh->positions) {
      for (const auto& v : triangle) {
        const double y = at.apply({v.x, v.y, v.z}).y;
        lo = std::min(lo, y), hi = std::max(hi, y);
      }
    }
  }
  in_hand = Pose::translation(0, -(lo + hi) / 2, 0) * in_hand;

  const Pose world = hand * in_hand;
  mjtNum m[9];
  for (std::size_t k = 0; k < 9; ++k) m[k] = world.r[k / 3][k % 3];
  mju_mat2Quat(item.orientation.data(), m);
  item.pose.x = world.t.x, item.pose.y = world.t.y, item.center_z = world.t.z;
  const double up = m[8];  // 아래는 RecyclableItem::sync 와 같다
  item.lying = std::abs(up) < 0.7;
  item.pose.theta = item.lying ? std::atan2(m[5], m[2]) : std::atan2(m[3], m[0]);
  item.z = item.center_z - std::abs(up) * item.length / 2 - std::sqrt(std::max(0.0, 1 - up * up)) * item.diameter / 2;
  item.height = 2 * (item.center_z - item.z);
  item.held = item.synced = true;
  return std::clamp((hi - lo) / 2 - 0.021, -0.010, 0.019);  // 0.021 = URDF 의 gripper_left_joint 자리
}

}  // namespace rl_recycling::sim

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s config.yaml --out DIR --count N --seed N\n", argv[0]);
    return 2;
  }
  try {
    rl_recycling::sim::scene_config = srf_engine::yaml::load(argv[1])["scene"];
    argv[1] = argv[0];
    return dataset_main(argc - 1, argv + 1);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "data_make: %s\n", error.what());
    return 1;
  }
}
