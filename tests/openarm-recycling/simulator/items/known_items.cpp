#include "items/known_items.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "items/neck_fit.hpp"
#include "srf_engine/math.hpp"

namespace openarm_recycling {

void KnownItems::update(const srf_simulator::World& world, const std::vector<LineItem>& items) {
  namespace math = srf_engine::math;
  std::vector<BeltItem> now;
  for (const auto& one : items) {
    if (!one.ended.empty()) continue;
    const auto* body = world.find(one.name);
    if (body == nullptr) continue;
    BeltItem item{one.name, one.item.kind, {}, {}, false, {}, {}, world.time()};
    double low = 1.0, high = 0.0;
    for (const auto& [name, part] : one.item.config.parts) {
      if (!part.collides) continue;
      if (part.shape == srf_simulator::SolidShape::Mesh) {
        for (const auto& p : part.mesh->positions) {
          for (std::size_t k = 0; k < 2; ++k) item.size[k] = std::max(item.size[k], 2.0 * std::abs(p[k]));
          low = std::min(low, static_cast<double>(p[2])), high = std::max(high, static_cast<double>(p[2]));
        }
        continue;
      }
      const bool round = part.shape == srf_simulator::SolidShape::Cylinder;
      item.round = item.round || round;
      item.size[0] = std::max(item.size[0], 2 * part.a), item.size[1] = std::max(item.size[1], 2 * (round ? part.a : part.b));
      low = std::min(low, part.z0), high = std::max(high, part.z0 + part.height);
    }
    item.size[2] = high - low;
    if (const auto neck = std::find_if(one.item.config.parts.begin(), one.item.config.parts.end(), [](const auto& part) { return part.first == NeckFit::kPart; }); neck != one.item.config.parts.end()) {
      const auto& p = neck->second;
      item.neck = {{p.x, p.y, p.z0 + p.height / 2 - (low + high) / 2}, {2 * p.a, 2 * (item.round ? p.a : p.b), p.height}};
    }
    const auto& q = body->orientation;  // w, x, y, z. 원점은 밑면의 가운데다
    const srf_engine::msgs::Transform base{{body->pose.x, body->pose.y, body->z}, {q[1], q[2], q[3], q[0]}};
    item.center = math::compose(base, {{0.0, 0.0, (low + high) / 2}, {}});
    if (item.center.translation.z < belt_top_ || std::abs(item.center.translation.y) > 0.2) continue;
    now.push_back(std::move(item));
  }
  const std::lock_guard lock(mutex_);
  for (auto& item : now) {
    const auto before = std::find_if(items_.begin(), items_.end(), [&](const auto& old) { return old.name == item.name; });
    if (before == items_.end() || item.time <= before->time) continue;
    const double dt = item.time - before->time;
    const auto &a = before->center.translation, &b = item.center.translation;
    item.velocity = {(b.x - a.x) / dt, (b.y - a.y) / dt, (b.z - a.z) / dt};
  }
  items_ = std::move(now);
}

std::vector<BeltItem> KnownItems::items() const {
  const std::lock_guard lock(mutex_);
  return items_;
}

}  // namespace openarm_recycling
