#include "items/shapes/made_shape.hpp"

#include "items/shapes/crusher.hpp"

namespace openarm_recycling {

Item MadeShape::make(Dice& dice) const {
  const bool crushed = dice.chance(values()["crushed"]);
  ShapeBuilder out;
  const bool rolls = build(out, dice);
  if (crushed) out.warp(Crusher::crushed(recipe_.crush, out.height(), dice));
  if (crushed && recipe_.crush.contains("crinkle")) out.facet();
  if (!crushed && dice.chance(values()["dented"])) out.warp(Crusher::dents(recipe_.crush, out.height(), dice));
  return out.finish(recipe_.kind, recipe_.name, crushed, rolls && !crushed, dice.range(values()["mass"]));
}

}  // namespace openarm_recycling
