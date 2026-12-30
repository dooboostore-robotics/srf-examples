#pragma once
// 네모난 것을 지어낸다: 우유팩 (지붕) · 멸균팩 · 과자 상자 · 골판지 상자 · 책 · 스티로폼 조각
#include "items/shapes/made_shape.hpp"

namespace openarm_recycling {

class PackShape : public MadeShape {
 public:
  using MadeShape::MadeShape;

 private:
  bool build(ShapeBuilder& out, Dice& dice) const override;
  static void flaps(ShapeBuilder& pack, Dice& dice, double x, double y, double z);  // 반 가로 · 반 세로 · 높이
};

}  // namespace openarm_recycling
