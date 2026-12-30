#include "engine/picking/held_item.hpp"

#include <algorithm>
#include <cmath>

#include "srf_engine/math.hpp"

namespace openarm_recycling {

double HeldItem::away(const srf_engine::msgs::Vector3& tip, const BeltItem& item) {
  const auto at = srf_engine::math::apply(srf_engine::math::inverse(item.center), tip);
  const auto out = [](double x, double size) { return std::max(0.0, std::abs(x) - size / 2); };
  return std::hypot(out(at.x, item.size[0]), out(at.y, item.size[1]), out(at.z, item.size[2]));
}

std::optional<BeltItem> HeldItem::find(const srf_engine::msgs::Vector3& tip, const std::vector<BeltItem>& items, const std::string& asked) {
  std::optional<BeltItem> out;
  double nearest = kNear;
  for (const auto& item : items) {
    const double far = away(tip, item);
    if (far > kNear) continue;
    if (item.name == asked) return item;
    if (far <= nearest) nearest = far, out = item;
  }
  return out;
}

}  // namespace openarm_recycling
