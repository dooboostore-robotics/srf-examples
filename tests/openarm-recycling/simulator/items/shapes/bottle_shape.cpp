#include "items/shapes/bottle_shape.hpp"

#include <algorithm>
#include <cmath>

#include "items/shapes/look.hpp"

namespace openarm_recycling {

using srf_simulator::lathe;
using srf_simulator::Surface;
using srf_simulator::Vec2f;
using srf_simulator::Vec3f;
using srf_simulator::wrapped_prism;

namespace {

constexpr double kPi = 3.14159265358979;

}  // namespace

bool BottleShape::build(ShapeBuilder& bottle, Dice& dice) const {
  double r = 0.0, h = 0.0;
  do r = dice.range(values()["diameter"]) / 2.0, h = std::max(dice.range(values()["height"]), 3.2 * r);
  while (ShapeBuilder::taken(values(), 2.0 * r, h));
  const auto& necks = values()["neck"].as_array();  // 목의 반지름 / 몸통의 반지름. 구간 몇 개
  const double neck = std::max(0.011, r * dice.range(necks[dice.index(necks.size())])), shoulder = h * dice.range(values()["shoulder"]), rise = h * dice.range(0.06, 0.14), curve = dice.range(0.8, 3.0);
  const double waist = dice.chance(values()["waisted"]) ? dice.range(0.08, 0.25) : 0.0, waist_at = dice.range(0.3, 0.7), waist_wide = dice.range(0.08, 0.2);
  const double ribs = dice.chance(values()["ribs"]) ? dice.range(0.01, 0.035) : 0.0, rib = dice.range(0.008, 0.02);
  const double shape = dice.range(0.0, 1.0), square = shape < values()["square"].as_double() ? dice.range(3.0, 5.0) : 2.0;
  const int flutes = square == 2.0 && shape > 1.0 - values()["fluted"].as_double() ? 5 + static_cast<int>(dice.index(12)) : 0;
  const double flute = dice.range(0.015, 0.05);
  const auto body = [&](double z) {  // 높이 z 에서의 반지름
    const double t = (z / h - waist_at) / waist_wide;
    return r * (1.0 - waist * std::exp(-t * t)) * (1.0 - ribs * std::pow(std::sin(kPi * z / rib), 2.0));
  };
  std::vector<Vec2f> profile{{0.0, 0.006}, {r * 0.55, 0.004}, {r * 0.75, 0.0}, {r * 0.92, 0.002}};
  for (double z = 0.008; z < shoulder; z += 0.003) profile.push_back({body(z), z});
  const double from = body(shoulder), end = h - rise;
  for (int i = 0; i <= 16; ++i) profile.push_back({neck + (from - neck) * std::pow(1.0 - std::pow(i / 16.0, curve), 1.0 / curve), shoulder + (end - shoulder) * i / 16.0});
  profile.push_back({neck, h - 0.002});

  srf_simulator::Surface label = ShapeBuilder::surface(prints().next(dice));
  if (values().contains("sheen")) label.metallic = dice.range(values()["sheen"]);
  const Coat body_coat = Look(values()["look"], prints()).next(dice), cap_coat = Look(values()["cap"], prints()).next(dice);
  bottle.add("shell", lathe(ShapeBuilder::fine(profile), 48), 0.0, body_coat.color, body_coat.surface);
  if (!dice.chance(values()["bare"])) {
    const double low = std::max(0.01, shoulder * dice.range(values()["label_low"])), high = std::min(shoulder, low + h * dice.range(values()["label"]));
    if (high - low > 0.012) bottle.add("label", wrapped_prism(1.0, 1.0, high - low, 48, [&](double, double t) { return body(low + t * (high - low)) + 0.0005; }), low, {1.0, 1.0, 1.0}, label);
  }
  // 몸은 네모나거나 골이 지고, 목으로 가며 둥글어진다
  const double oval = dice.range(values()["oval"]);
  if (square > 2.0 || flutes > 0 || oval < 1.0) bottle.warp([&](Vec3f p) {
    const double a = std::atan2(p[1], p[0]), full = std::clamp((end - p[2]) / std::max(1e-6, end - shoulder), 0.0, 1.0);
    const double by = square > 2.0 ? ShapeBuilder::corner(a, square) : 1.0 - flute * std::pow(std::sin(flutes * a / 2.0), 2.0);
    const double k = 1.0 + (by - 1.0) * full;
    return Vec3f{p[0] * k, p[1] * k * (1.0 + (oval - 1.0) * full), p[2]};
  });
  if (dice.chance(values()["capped"])) {
    const double wide = neck + dice.range(0.0015, 0.004), tall = std::min(rise * 0.9, dice.range(values()["cap_tall"]));
    std::vector<Vec2f> cap{{wide, h - tall}, {wide, h - 0.001}, {wide - 0.001, h}, {0.0, h}};
    if (dice.chance(values()["sport"])) cap = {{wide, h - tall}, {wide, h - 0.002}, {wide * 0.5, h}, {wide * 0.45, h + 0.014}, {0.0, h + 0.015}};  // 빨아 마시는 뚜껑
    bottle.add("cap", lathe(ShapeBuilder::fine(cap), 32), 0.0, cap_coat.color, cap_coat.surface);
    if (dice.chance(values()["pump"])) {  // 눌러 짜는 꼭지
      const double lift = h + dice.range(0.025, 0.045);
      bottle.add("stem", lathe({{0.004, h}, {0.004, lift}}, 12), 0.0, cap_coat.color, cap_coat.surface);
      bottle.add("spout", srf_simulator::warped(*srf_simulator::grid_box(0.022, 0.008, 0.005, 0.008), [=](Vec3f p) { return Vec3f{p[0] + 0.012, p[1], p[2] + lift}; }), 0.0, cap_coat.color, cap_coat.surface);
    }
  }

  return square == 2.0 && oval == 1.0;
}

}  // namespace openarm_recycling
