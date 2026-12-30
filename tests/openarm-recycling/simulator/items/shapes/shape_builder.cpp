#include "items/shapes/shape_builder.hpp"

#include <algorithm>
#include <cmath>

namespace openarm_recycling {

using srf_simulator::SolidPart;
using srf_simulator::SolidShape;
using srf_simulator::Surface;
using srf_simulator::Vec2f;
using srf_simulator::Vec3f;

void ShapeBuilder::add(const std::string& name, const Mesh& mesh, double z, const std::array<double, 3>& color, Surface surface) {
  SolidPart part;
  part.shape = SolidShape::Mesh;
  part.mesh = z == 0.0 ? mesh : srf_simulator::warped(*mesh, [z](Vec3f p) { return Vec3f{p[0], p[1], p[2] + z}; });
  part.color = color, part.surface = std::move(surface), part.collides = false;
  parts_.emplace_back(name, std::move(part));
}

void ShapeBuilder::warp(const Map& map) {
  for (auto& [name, part] : parts_) part.mesh = srf_simulator::warped(*part.mesh, map);
}

void ShapeBuilder::facet() {
  for (auto& [name, part] : parts_) part.mesh = faceted(*part.mesh);
}

double ShapeBuilder::height() const {
  float top = 0.0F;
  for (const auto& [name, part] : parts_) for (const auto& p : part.mesh->positions) top = std::max(top, p[2]);
  return top;
}

ShapeBuilder::Mesh ShapeBuilder::faceted(const srf_simulator::Mesh& mesh) {
  auto out = std::make_shared<srf_simulator::Mesh>();
  for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
    const auto &a = mesh.positions[mesh.indices[i]], &b = mesh.positions[mesh.indices[i + 1]], &c = mesh.positions[mesh.indices[i + 2]];
    const std::array<float, 3> u{b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    std::array<float, 3> n{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
    const float length = std::hypot(n[0], n[1], n[2]);
    if (length < 1e-12F) continue;
    for (float& one : n) one /= length;
    for (std::size_t k = 0; k < 3; ++k) out->positions.push_back(mesh.positions[mesh.indices[i + k]]), out->uvs.push_back(mesh.uvs[mesh.indices[i + k]]), out->normals.push_back(n), out->indices.push_back(static_cast<std::uint32_t>(out->indices.size()));
  }
  srf_simulator::smooth_normals(*out, 0.35);
  return out;
}

double ShapeBuilder::corner(double angle, double square) { return std::pow(std::pow(std::abs(std::cos(angle)), square) + std::pow(std::abs(std::sin(angle)), square), -1.0 / square); }

Item ShapeBuilder::finish(const std::string& kind, const std::string& variant, bool crushed, bool rolls, double mass) {
  std::array<float, 3> low{1.0F, 1.0F, 1.0F}, high{-1.0F, -1.0F, -1.0F};
  for (const auto& [name, part] : parts_) for (const auto& p : part.mesh->positions) for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], p[k]), high[k] = std::max(high[k], p[k]);
  const double x = (low[0] + high[0]) / 2.0, y = (low[1] + high[1]) / 2.0;
  for (auto& [name, part] : parts_) {  // 옮기기만 한다: 법선은 그대로
    auto moved = std::make_shared<srf_simulator::Mesh>(*part.mesh);
    for (auto& p : moved->positions) p = {static_cast<float>(p[0] - x), static_cast<float>(p[1] - y), p[2] - low[2]};
    part.mesh = std::move(moved);
  }

  SolidPart solid;
  solid.a = (high[0] - low[0]) / 2.0, solid.b = (high[1] - low[1]) / 2.0, solid.height = high[2] - low[2], solid.visible = false;
  solid.shape = rolls ? SolidShape::Cylinder : SolidShape::Box;
  Item item{kind, variant, crushed, solid.height, std::max(solid.a, solid.b), {}};
  item.config.name = variant;
  item.config.body_type = srf_simulator::BodyType::Dynamic;
  item.config.physics.mass = mass;
  item.config.parts = std::move(parts_);
  item.config.parts.emplace_back("solid", solid);
  return item;
}

bool ShapeBuilder::taken(const srf_engine::Json& values, double across, double height) {
  const auto& sizes = values["avoid"].as_array();
  const double apart = values["apart"].as_double();
  return std::any_of(sizes.begin(), sizes.end(), [&](const auto& one) { return std::abs(one.as_array().at(0).as_double() - across) < apart && std::abs(one.as_array().at(1).as_double() - height) < apart; });
}

Surface ShapeBuilder::surface(const Print& print) {
  Surface out{print.path};
  out.gloss = print.gloss.value_or(1.0), out.roughness = print.roughness, out.metallic = print.metallic;
  return out;
}

Surface ShapeBuilder::metal(double roughness) {
  Surface out;
  out.gloss = 0.8, out.roughness = roughness, out.metallic = 1.0;
  return out;
}

std::vector<Vec2f> ShapeBuilder::fine(const std::vector<Vec2f>& profile, double step) {
  std::vector<Vec2f> out{profile.front()};
  for (std::size_t i = 1; i < profile.size(); ++i) {
    const auto& a = profile[i - 1];
    const auto& b = profile[i];
    const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(b[0] - a[0], b[1] - a[1]) / step)));
    for (int k = 1; k <= n; ++k) out.push_back({a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n});
  }
  return out;
}

}  // namespace openarm_recycling
