#include "scene/scene_maker.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "items/item_placement.hpp"
#include "srf_engine/util/yaml.hpp"

namespace openarm_recycling::data_make {

using srf_engine::Json;
using srf_simulator::ObjectConfig;
using srf_simulator::WorldConfig;
using srf_simulator::render::Vec3;

namespace {

// line/belt/mesh_1 → 물건 line 안의 물건 belt 의 부품 mesh_1. 부품 이름이 없는 물건은 floor/
srf_simulator::SolidPart& part_at(std::vector<ObjectConfig>& objects, const std::string& path) {
  const auto slash = path.find('/');
  const std::string name = path.substr(0, slash), rest = path.substr(slash + 1);
  const auto object = std::find_if(objects.begin(), objects.end(), [&](const ObjectConfig& one) { return one.name == name; });
  if (slash == std::string::npos || object == objects.end()) throw std::runtime_error("surfaces: no object for " + path);
  if (rest.find('/') != std::string::npos) return part_at(object->objects, rest);
  const auto part = std::find_if(object->parts.begin(), object->parts.end(), [&](const auto& one) { return one.first == rest; });
  if (part == object->parts.end()) throw std::runtime_error("surfaces: no part for " + path);
  return part->second;
}

}  // namespace

SceneMaker::SceneMaker(const Json& config, const std::string& file, LineWorld line, const ItemShop& shop, const srf_simulator::Paths& paths, double top) : config_(config), file_(file), line_(std::move(line)), shop_(shop), paths_(paths), top_(top) { line_.stop_belt(); }

SettledBelt SceneMaker::make(const srf_simulator::render::Pose& robot, const Stance& stance, Dice& dice) const {
  LineWorld line = line_;
  line.raise_robots(stance.raise), line.move_back_robots(stance.back), line.widen_belt(stance.wide);
  WorldConfig& world = line.config();
  world.robots.clear();
  SettledBelt out;
  furnish(world, robot.t.y < 0.0 ? 1.0 : -1.0, dice);
  repaint(world, config_["surfaces"], paths_.packages.at("srf_simulator") + "/textures/", dice);
  out.items = drop(world, robot.t.x, stance.wide, dice);
  out.speed = dice.chance(config_["belt"]["still"]) ? 0.0 : dice.range(config_["belt"]["speed"]);
  out.world = std::make_unique<srf_simulator::World>(world);
  for (int i = 0; i < static_cast<int>(config_["drop"]["settle"].as_double() / 0.01); ++i) out.world->step(0.01);
  return out;
}

void SceneMaker::repaint(WorldConfig& world, const Json& surfaces, const std::string& textures, Dice& dice) const {
  for (const auto& one : surfaces.as_array()) {
    const bool change = dice.chance(one["chance"]);
    const std::string picked = dice.pick(one["textures"]), texture = picked.find("://") == std::string::npos ? textures + picked : srf_engine::yaml::resolve_path(picked, file_, paths_);
    const double size = dice.range(one["size"]), shade = dice.range(one["shade"]), tint = one["tint"].as_double();
    const auto color = dice.color(1.0 - tint, 1.0);
    if (!change) continue;
    auto& part = part_at(world.objects, one["part"].as_string());
    part.surface.texture = texture, part.surface.size = size;
    for (std::size_t k = 0; k < 3; ++k) part.color[k] = shade * color[k];
  }
}

void SceneMaker::furnish(WorldConfig& world, double far, Dice& dice) const {
  const Json& backdrop = config_["backdrop"];
  const auto load = [&](const std::string& path, const std::string& name) {
    ObjectConfig object = ObjectConfig::load(srf_engine::yaml::resolve_path(path, file_, paths_), paths_);
    object.name = name, object.body_type = srf_simulator::BodyType::Static;
    return object;
  };
  world.objects.push_back(load(backdrop["wall"]["file"].as_string(), "wall"));
  world.objects.back().pose.y = far * backdrop["wall"]["y"].as_double();
  const int count = dice.count(backdrop["count"]);
  for (int i = 0; i < count; ++i) {
    ObjectConfig object = load(dice.pick(backdrop["files"]), "backdrop_" + std::to_string(i));
    const double x = dice.range(backdrop["x"]), y = far * dice.range(backdrop["y"]);
    object.pose = {x, y, 0.0, 0.0, 0.0, dice.angle()};
    world.objects.push_back(std::move(object));
  }
}

// 벨트 위 공중에 겹치지 않게 띄운다: 겹친 채 시작하면 물리가 튕겨 낸다
std::map<std::string, Item> SceneMaker::drop(WorldConfig& world, double center, double wide, Dice& dice) const {
  const Json& config = config_["drop"];
  std::map<std::string, Item> items;
  std::vector<std::pair<Vec3, double>> balls;
  const int count = dice.chance(config["empty"]) ? 0 : dice.count(config["count"]);
  const bool heap = dice.chance(config["heap"]);  // 한곳에 몰린 장면
  const double heap_x = center + dice.range(config["x"]);
  std::vector<std::string> twins;  // 헷갈리기 쉬운 짝: 한 장면에서 나란히 배운다
  if (count > 1 && dice.chance(config["pair"])) {
    const auto& pairs = config["pairs"].as_array();
    for (const auto& name : pairs[dice.index(pairs.size())].as_array()) twins.push_back(name.as_string());
  }
  const double twins_x = center + dice.range(config["x"]);
  for (int i = 0; i < count; ++i) {
    const bool twin = static_cast<std::size_t>(i) < twins.size();
    Item item = twin ? shop_.make(twins[static_cast<std::size_t>(i)], dice) : shop_.make(dice);
    double x = center + dice.range(config["x"]);
    if (heap) x = heap_x + (x - heap_x) * 0.25;
    if (twin) x = twins_x + dice.range(-0.12, 0.12);
    const double y = wide * dice.range(config["y"]), ball = std::hypot(item.height / 2, item.radius), drawn = dice.range(0.0, 1.0), lying = config["lying"].as_double(), tilted = config["tilted"].as_double();
    ItemPlacement placement;
    placement.tip = drawn < lying ? ItemPlacement::lying(item) : drawn < lying + tilted ? dice.range(0.0, 3.1416) : ItemPlacement::kStanding;
    placement.roll = dice.angle(), placement.yaw = dice.angle();
    double z = top_ + 0.01 + placement.middle_height(item);
    const auto hit = [&](const auto& other) { return std::hypot(other.first.x - x, other.first.y - y, other.first.z - z) < other.second + ball; };
    while (std::any_of(balls.begin(), balls.end(), hit)) z += 0.03;
    balls.push_back({{x, y, z}, ball});
    item.config.name = "item_" + std::to_string(i);
    item.config.pose = placement.pose(item, {x, y, z});
    world.objects.push_back(item.config);
    items.emplace(item.config.name, std::move(item));
  }
  return items;
}


}  // namespace openarm_recycling::data_make
