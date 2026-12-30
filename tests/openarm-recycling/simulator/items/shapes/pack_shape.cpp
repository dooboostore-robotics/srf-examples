#include "items/shapes/pack_shape.hpp"

#include <algorithm>
#include <cmath>

#include "items/shapes/look.hpp"

namespace openarm_recycling {

using srf_simulator::Vec3f;

bool PackShape::build(ShapeBuilder& pack, Dice& dice) const {
  double x = 0.0, z = 0.0;
  do x = dice.range(values()["width"]) / 2.0, z = 2.0 * x * dice.range(values()["tall"]);
  while (ShapeBuilder::taken(values(), 2.0 * x, z));
  const double y = x * dice.range(values()["depth"]);
  const Coat coat = Look(values()["look"], prints()).next(dice);
  srf_simulator::Mesh box = *srf_simulator::grid_box(x, y, z / 2.0, 0.006);
  for (std::size_t i = 0; i < box.uvs.size(); ++i) if (box.normals[i][0] + box.normals[i][1] + box.normals[i][2] > 0.0F) box.uvs[i][1] = -box.uvs[i][1];  // 이 세 면은 그림이 거울에 비친다: 뒤집힌 글자로 종이팩을 알아보면 안 된다
  pack.add("skin", std::make_shared<srf_simulator::Mesh>(std::move(box)), z / 2.0, coat.color, coat.over(2.0 * std::max({x, y, z / 2.0})));
  if (dice.chance(values()["gable"])) {  // 우유팩의 지붕: 위가 한 줄로 모인다
    const double eave = z * dice.range(0.7, 0.82), ridge = z * 0.93;
    pack.warp([=](Vec3f p) { return Vec3f{p[0], p[1] * (1.0 - 0.96 * std::clamp((p[2] - eave) / (ridge - eave), 0.0, 1.0)), p[2]}; });
  }
  if (dice.chance(values()["flaps"])) flaps(pack, dice, x, y, z);
  if (dice.chance(values()["spout"])) {  // 돌려 여는 뚜껑
    const double r = std::min(0.012, 0.6 * y), tall = dice.range(0.008, 0.014), at = dice.range(-0.4, 0.4) * x;
    pack.add("spout", srf_simulator::warped(*srf_simulator::lathe(ShapeBuilder::fine({{r, 0.0}, {r, tall}, {0.0, tall}}), 24), [=](Vec3f p) { return Vec3f{p[0] + at, p[1], p[2] + z}; }), 0.0, dice.chance(0.4) ? std::array<double, 3>{0.8, 0.8, 0.8} : dice.color(0.1, 0.9), {});
  }
  if (dice.chance(values()["straw"])) {  // 꽂힌 빨대
    const double lean = dice.range(-0.6, 0.6), tall = dice.range(0.03, 0.07), at = 0.6 * x;
    pack.add("straw", srf_simulator::warped(*srf_simulator::lathe(ShapeBuilder::fine({{0.0025, 0.0}, {0.0025, tall}, {0.0, tall}}), 12), [=](Vec3f p) { return Vec3f{p[0] + at + p[2] * std::sin(lean), p[1], p[2] * std::cos(lean) + z}; }), 0.0, dice.chance(0.6) ? std::array<double, 3>{0.8, 0.8, 0.78} : dice.color(0.2, 0.9), {});
  }
  return false;
}

// 열린 상자: 위의 네 날개가 벌어지고 속이 어둡다
void PackShape::flaps(ShapeBuilder& pack, Dice& dice, double x, double y, double z) {
  const double shade = dice.range(0.75, 1.0);
  const std::array<double, 3> board = dice.chance(0.6) ? std::array<double, 3>{0.62 * shade, 0.5 * shade, 0.38 * shade} : std::array<double, 3>{0.68 * shade, 0.67 * shade, 0.64 * shade};
  pack.add("hollow", srf_simulator::grid_box(0.94 * x, 0.94 * y, 0.0002, 0.01), z + 0.0004, {0.25 * board[0], 0.25 * board[1], 0.25 * board[2]}, {});
  const double tall = std::min(x, y) * dice.range(0.7, 1.0);
  for (int side = 0; side < 4; ++side) {
    const bool along = side < 2;  // 경첩이 x 를 따라 간다
    const double sign = side % 2 ? 1.0 : -1.0, half = along ? x : y, edge = along ? y : x, lean = dice.range(0.2, 2.6);
    pack.add("flap_" + std::to_string(side), srf_simulator::warped(*srf_simulator::grid_box(0.97 * half, tall / 2.0, 0.0004, 0.008), [=](Vec3f p) {
      const double up = p[1] + tall / 2.0, out = sign * (edge + up * std::sin(lean) + p[2] * std::cos(lean)), high = z + up * std::cos(lean) - p[2] * std::sin(lean);
      return along ? Vec3f{p[0], out, high} : Vec3f{out, p[0], high};
    }), 0.0, board, {});
  }
}

}  // namespace openarm_recycling
