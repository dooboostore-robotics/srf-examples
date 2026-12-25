// 재활용품 카탈로그: 종류별 여러 변형 (크기는 OpenMANIPULATOR-X 그리퍼로 집을 수 있는 범위).
//   모양 · 그림은 srf-simulator 기본 물건 (data/objects 의 coca_cola_can · pokemon_soda_bottle · emong_carton_*.yaml — 실측 치수 · 제품 사진) 을 그대로 쓴다.
//   여기서는 변형 (찌그러짐 · 라벨 · 맛) 을 고르고, 미션이 쓰는 값 (굵기 · 눕는 면 · 든 음료) 을 정한다
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>

#include "srf_simulator/config/object_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "world/recycling_world.hpp"

namespace srf_recycling_ws::sim {

namespace {

using srf_simulator::render::Material;

Material clear_plastic(srf_simulator::render::Color tint, float opacity) {
  Material m = srf_simulator::render::solid(tint, 0.7F, 80.0F);
  m.blend = srf_simulator::render::Blend::Alpha;
  m.see_through = true;
  m.opacity = opacity;
  return m;
}

// 물건의 화면 조각 (원점에 서 있는 모습) → 물품 부품. 접촉 그림자 판은 뺀다 (물품은 눕고 들린다)
void take_parts(RecyclableItem& item, const srf_simulator::Solid& object) {
  std::vector<srf_simulator::RobotVisual> visuals;
  object.visuals(visuals);
  visuals.erase(std::remove_if(visuals.begin(), visuals.end(), [](const srf_simulator::RobotVisual& v) { return v.decal; }), visuals.end());
  std::vector<srf_simulator::render::Instance> instances;
  srf_simulator::render::add_visual_instances(visuals, -1, instances);
  for (auto& instance : instances) item.parts.push_back({std::move(instance.mesh), instance.pose, instance.material});
}

// 물건 파일은 한 번만 읽는다. 모양은 파일의 one_of 가운데 seed 가 고른다
srf_simulator::ObjectConfig object_file(const std::string& name, std::uint32_t seed) {
  static std::map<std::string, srf_simulator::ObjectConfig> files;
  auto found = files.find(name);
  if (found == files.end()) found = files.emplace(name, srf_simulator::ObjectConfig::load("package://srf_simulator/objects/" + name + ".yaml", srf_simulator::with_simulator_package({}))).first;
  auto config = found->second;
  config.seed = srf_simulator::Seed{seed};
  return config;
}
// 부딪히는 모양 (캔 · 종이팩은 하나뿐이다)
srf_simulator::SolidPart body_of(const srf_simulator::ObjectConfig& config) {
  for (const auto& [name, part] : config.shape(*config.seed->number).parts)
    if (part.collides) return part;
  throw std::runtime_error(config.name + ": 부딪히는 모양이 없다");
}

// 코카-콜라 250ml 캔 (이 시뮬레이터의 캔류는 이것 하나). 25 % 는 찌그러졌다 (높이 110 mm)
void can(RecyclableItem& item, std::mt19937& rng) {
  const bool crushed = std::bernoulli_distribution(0.25)(rng);
  const auto config = object_file(crushed ? "coca_cola_can_crushed" : "coca_cola_can", static_cast<std::uint32_t>(rng()));
  const auto body = body_of(config);
  item.diameter = 2.0 * body.a, item.length = body.height;
  item.can_lie = true;
  item.variant = crushed ? "can/crushed_coca_cola_250ml" : "can/coca_cola_250ml";
  take_parts(item, srf_simulator::Solid(config));
}

// 포켓몬 몬스터볼 소다맛 220ml PET (이 시뮬레이터의 페트병은 이것 하나). 30 % 는 라벨을 뜯은 빈 병, 라벨 있는 병의 25 % 는 찌그러졌다
void bottle(RecyclableItem& item, std::mt19937& rng) {
  constexpr double kDiameter = 0.0528, kHeight = 0.170;  // 실측: 몸통 외접원 지름, 뚜껑까지의 높이
  constexpr double kBase = 0.010, kBodyTop = 0.114;       // 음료가 차는 몸통
  item.diameter = kDiameter;
  item.length = kHeight;
  item.can_lie = true;
  const bool bare = std::bernoulli_distribution(0.3)(rng);
  const bool crushed = !bare && std::bernoulli_distribution(0.25)(rng);
  item.variant = bare ? "pet/monster_ball_soda_220ml_bare" : crushed ? "pet/crushed_monster_ball_soda_220ml" : "pet/monster_ball_soda_220ml";
  // 투명 몸통 안쪽 음료: 25 % 빈 병, 25 % 가득, 나머지는 10 ~ 90 % (병이 눕거나 서도 맞게 add_render 가 그린다)
  const double pick_fill = std::uniform_real_distribution<double>(0.0, 1.0)(rng);
  item.fill = pick_fill < 0.25 ? 0.0 : pick_fill < 0.5 ? 1.0 : std::uniform_real_distribution<double>(0.1, 0.9)(rng);
  item.fill_radius = kDiameter / 2 * 0.85;
  item.fill_start = kBase;
  item.fill_length = kBodyTop - kBase;
  item.fill_material = clear_plastic({0.55F, 0.75F, 0.9F}, 0.4F);
  take_parts(item, srf_simulator::Solid(object_file(bare ? "pokemon_soda_bottle_bare" : crushed ? "pokemon_soda_bottle_crushed" : "pokemon_soda_bottle", static_cast<std::uint32_t>(rng()))));
}

// 남양 에몽 190ml 우유팩 (종이류): 초코에몽 · 말차에몽 반반, 25 % 는 찌그러졌다 (앞뒤로 눌려 얇고 낮다)
void milk_carton(RecyclableItem& item, std::mt19937& rng) {
  const bool matcha = std::bernoulli_distribution(0.5)(rng);
  const bool crushed = std::bernoulli_distribution(0.25)(rng);
  const std::string flavor = matcha ? "matcha" : "choco";
  const auto config = object_file("emong_carton_" + flavor + (crushed ? "_crushed" : ""), static_cast<std::uint32_t>(rng()));
  const auto body = body_of(config);
  item.can_lie = true;  // 우유팩도 눕는다 (바닥에 닿는 면은 roll 로 정한다)
  item.lay_thin = 2.0 * body.a;
  item.diameter = item.lay_wide = 2.0 * body.b;
  item.length = body.height;
  item.variant = (crushed ? "paper/crushed_" : "paper/") + flavor + "_emong_190ml";
  take_parts(item, srf_simulator::Solid(config));
}

}  // namespace

// 물품은 이 세 가지뿐: 코카-콜라 캔 · 몬스터볼 소다 PET · 에몽 우유팩 (Unknown/Other 는 만들지 않는다)
void build_item(RecyclableItem& item, std::mt19937& rng) {
  switch (item.category) {
    case Category::Can: can(item, rng); break;
    case Category::Pet: bottle(item, rng); break;
    case Category::Paper: milk_carton(item, rng); break;
    case Category::Unknown:
    case Category::Other: break;
  }
}

}  // namespace srf_recycling_ws::sim
