#include "items/file_items.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace openarm_recycling {

using srf_engine::Json;
using srf_simulator::SolidPart;
using srf_simulator::SolidShape;

namespace {

bool listed(const Json& names, const std::string& name) {  // plain_mesh_2 · crushed_mesh_2 도 mesh_2 다: 물건 파일마다 앞머리만 다르다
  const auto& all = names.as_array();
  return std::any_of(all.begin(), all.end(), [&](const Json& one) { return name.ends_with(one.as_string()); });
}

std::shared_ptr<const srf_simulator::Mesh> baked(const SolidPart& part, double x, double y, double z) {
  auto mesh = std::make_shared<srf_simulator::Mesh>(*part.mesh);
  const auto c = static_cast<float>(std::cos(part.yaw)), s = static_cast<float>(std::sin(part.yaw));
  const std::array<float, 3> scale{static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)}, at{static_cast<float>(part.x), static_cast<float>(part.y), static_cast<float>(part.z0)};
  for (auto& p : mesh->positions) p = {(c * p[0] - s * p[1] + at[0]) * scale[0], (s * p[0] + c * p[1] + at[1]) * scale[1], (p[2] + at[2]) * scale[2]};
  for (auto& n : mesh->normals) {
    n = {(c * n[0] - s * n[1]) / scale[0], (s * n[0] + c * n[1]) / scale[1], n[2] / scale[2]};
    const float length = std::max(1e-9F, std::hypot(n[0], n[1], n[2]));
    for (float& v : n) v /= length;
  }
  return mesh;
}

}  // namespace

FileItems::FileItems(std::string kind, const Json& values, PrintSource& prints, const std::string& file, const srf_simulator::Paths& paths)
    : kind_(std::move(kind)), textures_(paths.packages.at("srf_simulator") + "/textures/"), values_(values), prints_(prints) {
  for (const auto& one : values["files"].as_array()) (one.as_string().find("crushed") == std::string::npos ? whole_ : crushed_).push_back(srf_simulator::ObjectConfig::load(srf_engine::yaml::resolve_path(one.as_string(), file, paths), paths));
  if (whole_.empty()) throw std::runtime_error("items: " + kind_ + " needs a whole file");
  if (values.contains("measured") && values["measured"].contains("files")) for (const auto& one : values["measured"]["files"].as_array()) measured_.push_back(srf_simulator::ObjectConfig::load(srf_engine::yaml::resolve_path(one.as_string(), file, paths), paths));
}

Item FileItems::make(Dice& dice) const {
  const bool measured = !measured_.empty() && dice.chance(values_["measured"]["share"]);
  const bool crushed = !measured && !crushed_.empty() && dice.chance(values_["crushed"]);
  const auto& objects = measured ? measured_ : crushed ? crushed_ : whole_;
  Item item{kind_, {}, crushed, 0.0, 0.0, objects[dice.index(objects.size())]};
  item.variant = std::filesystem::path(item.config.files.empty() ? item.config.name : item.config.files.back()).stem().string();
  if (const auto shape = dice.index(1 + item.config.one_of.size()); shape > 0) item.config.parts = item.config.one_of[shape - 1].parts;
  item.config.one_of.clear();
  if (measured) {
    reshape(item, 1.0, 1.0, 1.0);  // 크기와 무늬는 그대로, 높이와 굵기만 잰다
    return item;
  }
  paint(item, dice);
  const double across = dice.range(values_["across"]);
  reshape(item, across * (item.crushed ? dice.range(values_["flat"]) : 1.0), across, dice.range(values_["along"]));
  return item;
}

// 겉그림: 이 물건들만 외우지 않게 무늬 · 색을 바꾼다. 투명한 몸 (shell) 과 뚜껑 (cap) 은 색만
void FileItems::paint(Item& item, Dice& dice) const {
  const Json& look = values_["look"];
  const bool print = dice.chance(look["print"]), bare = dice.chance(look["bare"]);
  const Print drawn = prints_.next(dice);
  const auto tint = dice.chance(look["tint"]) ? dice.color(0.15, 1.0) : std::array<double, 3>{1.0, 1.0, 1.0};
  const auto glass = dice.color(0.45, 0.95), cap = dice.color(0.05, 0.95);
  const double clear = look.contains("clear") ? dice.range(look["clear"]) : 1.0;
  for (auto& [name, part] : item.config.parts) {
    if (!part.visible) continue;
    if (listed(look["shell"], name) || (bare && listed(look["label"], name))) {  // 라벨 자리의 몸통은 따로 없다: 라벨을 떼면 라벨의 메시가 맑은 몸통이 된다
      part.color = glass, part.surface.opacity = clear, part.surface.texture = textures_ + "plastic_1.jpg";
    } else if (listed(look["skin"], name) || listed(look["label"], name)) {
      if (bare) part.surface.texture = textures_ + "brushed_metal.jpg", part.surface.metallic = 1.0;  // 그림이 없는 알루미늄 캔
      else if (print) {
        part.surface.texture = drawn.path;
        if (drawn.gloss) part.surface.gloss = *drawn.gloss;
        if (drawn.roughness) part.surface.roughness = drawn.roughness;
        if (drawn.metallic) part.surface.metallic = drawn.metallic;
      }
      if (!bare) for (std::size_t k = 0; k < 3; ++k) part.color[k] *= tint[k];
    } else if (listed(look["cap"], name)) {
      part.color = cap;
    }
  }
}

// 축마다 늘인다. 돌려 놓은 부품도 물건의 축으로 늘어나게 메시에 자리를 구워 넣는다
void FileItems::reshape(Item& item, double x, double y, double z) {
  for (auto& [name, part] : item.config.parts) {
    if (part.shape == SolidShape::Mesh) {
      part.mesh = baked(part, x, y, z);
      part.x = part.y = part.z0 = part.yaw = 0.0;
      if (part.collides) for (const auto& p : part.mesh->positions) item.height = std::max(item.height, static_cast<double>(p[2])), item.radius = std::max({item.radius, static_cast<double>(std::abs(p[0])), static_cast<double>(std::abs(p[1]))});
      continue;
    }
    part.x *= x, part.y *= y, part.z0 *= z, part.height *= z;
    if (part.shape == SolidShape::Cylinder && part.collides && x < 0.85 * y) part.shape = SolidShape::Box, part.b = part.a;  // 납작해진 캔은 구르지 않는다
    const bool turned = std::abs(std::sin(part.yaw)) > 0.7;
    part.a *= part.shape == SolidShape::Box ? (turned ? y : x) : std::sqrt(x * y);
    part.b *= turned ? x : y;
    if (part.collides) item.height = std::max(item.height, part.z0 + part.height), item.radius = std::max({item.radius, part.a, part.shape == SolidShape::Box ? part.b : 0.0});
  }
}

}  // namespace openarm_recycling
