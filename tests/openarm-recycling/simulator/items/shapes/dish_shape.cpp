#include "items/shapes/dish_shape.hpp"

#include <algorithm>
#include <cmath>

#include "items/shapes/look.hpp"

namespace openarm_recycling {

using srf_simulator::lathe;
using srf_simulator::Vec3f;

bool DishShape::build(ShapeBuilder& out, Dice& dice) const {
  double wide = 0.0, h = 0.0;  // 바닥의 지름 · 높이
  do wide = dice.range(values()["diameter"]), h = wide * dice.range(values()["tall"]);
  while (ShapeBuilder::taken(values(), wide, h));
  const double low = wide / 2.0, high = low * dice.range(values()["taper"]), rim = dice.range(values()["rim"]), wall = std::min(values().contains("wall") ? dice.range(values()["wall"]) : 0.0015, h / 4.0);
  const double ribs = dice.chance(values()["ribs"]) ? dice.range(0.01, 0.03) : 0.0, count = 3.0 + static_cast<double>(dice.index(8));
  const double square = dice.chance(values()["square"]) ? dice.range(3.5, 7.0) : 2.0, oval = values().contains("oval") ? dice.range(values()["oval"]) : 1.0;
  const Coat outside = Look(values()["look"], prints()).next(dice);
  const bool lined = values().contains("inside");  // 겉만 인쇄한 것은 안이 바탕의 색이다
  const Coat inside = lined ? Look(values()["inside"], prints()).next(dice) : outside;

  out.add("skin", srf_simulator::wrapped_prism(low, high, h, 48, [&](double, double t) { return 1.0 - ribs * std::pow(std::sin(3.14159265 * count * t), 2.0); }), 0.0, outside.color, outside.surface);
  out.add("inside", lathe(ShapeBuilder::fine({{high, h - wall}, {high + rim, h - wall}, {high + rim, h}, {high - wall, h}, {low - wall, wall}, {0.0, wall}}), 48), 0.0, inside.color, inside.surface);
  out.add("foot", lathe(ShapeBuilder::fine({{0.0, 0.0}, {low, 0.0}}), 48), 0.0, inside.color, inside.surface);
  if (square > 2.0 || oval < 1.0) out.warp([=](Vec3f p) {
    const double k = ShapeBuilder::corner(std::atan2(p[1], p[0]), square);
    return Vec3f{p[0] * k, p[1] * k * oval, p[2]};
  });
  if (dice.chance(values()["lid"])) {  // 한쪽이 붙은 채 열린 뚜껑
    const double lean = dice.range(0.3, 1.9), c = std::cos(lean), s = std::sin(lean);
    out.add("lid", srf_simulator::warped(*lathe(ShapeBuilder::fine({{0.0, 0.0}, {high * 0.75, 0.0}, {high * 0.78, 0.0012}, {high * 0.96, 0.0012}}), 40), [=](Vec3f p) {
      const double x = p[0] - high;  // 경첩은 +x 의 테
      return Vec3f{high + c * x + s * p[2], p[1], h - s * x + c * p[2]};
    }), 0.0, inside.color, inside.surface);
  }
  return square == 2.0 && oval == 1.0 && h > wide;
}

}  // namespace openarm_recycling
