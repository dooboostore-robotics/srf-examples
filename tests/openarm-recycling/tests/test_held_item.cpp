// 손끝에 걸린 것이 무엇인지: 시킨 것이 먼저, 없으면 곁의 것, 멀면 모르는 것
#include <cstdio>
#include <cstdlib>
#include <string>

#include "engine/picking/held_item.hpp"

using namespace openarm_recycling;

namespace {
void check(bool ok, const std::string& what) {
  std::printf("%s: %s\n", ok ? "ok" : "failed", what.c_str());
  if (!ok) std::exit(1);
}

BeltItem can(const std::string& name, const std::string& kind, double x, double z) {
  BeltItem item;
  item.name = name, item.kind = kind, item.center.translation = {x, 0.0, z}, item.size = {0.066, 0.066, 0.12}, item.round = true;
  return item;
}
}  // namespace

int main() {
  const srf_engine::msgs::Vector3 tip{0.0, 0.0, 1.1};
  const auto asked = can("item_1", "metal", 0.0, 1.08), left = can("item_1", "metal", 0.1, 0.92), neighbour = can("item_2", "plastic", 0.01, 1.08);
  check(HeldItem::find(tip, {neighbour, asked}, "item_1")->name == "item_1", "the item that was asked for comes first");
  check(HeldItem::find(tip, {left, neighbour}, "item_1")->kind == "plastic", "a neighbour in the hand is known as itself, with its own kind");
  check(!HeldItem::find(tip, {left}, "item_1"), "an item that stayed on the belt is not in the hand");
  auto lying = can("item_3", "plastic", 0.09, 1.1);
  lying.size = {0.066, 0.066, 0.24}, lying.center.rotation = {0.0, 0.7071068, 0.0, 0.7071068};
  check(HeldItem::find(tip, {lying}, "item_3").has_value(), "a long item held at its end is in the hand");
  std::puts("ok");
}
