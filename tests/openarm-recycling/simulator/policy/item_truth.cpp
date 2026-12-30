#include "policy/item_truth.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/physics.hpp"

namespace openarm_recycling {

namespace math = srf_engine::math;
using srf_engine::msgs::Vector3;

void ItemTruth::update(const srf_simulator::World& world, const std::vector<LineItem>& items) {
  const auto* physics = world.physics();
  if (physics == nullptr || physics->data() == nullptr) return;
  const auto* model = physics->model();
  const auto* data = physics->data();
  std::map<std::string, Seen> now;
  std::map<int, Seen*> bodies;
  for (const auto& one : items) {
    if (!one.ended.empty()) continue;
    const auto* solid = dynamic_cast<const srf_simulator::Solid*>(world.find(one.name));
    const int body = solid == nullptr ? -1 : physics->body(solid->body);
    if (body < 0 || model->body_jntnum[body] != 1) continue;
    Seen seen;
    double low = 1.0, high = 0.0;
    for (const auto& [name, part] : one.item.config.parts) {
      if (!part.collides) continue;
      const bool round = part.shape == srf_simulator::SolidShape::Cylinder;
      seen.round = seen.round || round;
      seen.half[0] = std::max(seen.half[0], part.a), seen.half[1] = std::max(seen.half[1], round ? part.a : part.b);
      low = std::min(low, part.z0), high = std::max(high, part.z0 + part.height);
    }
    seen.half[2] = (high - low) / 2;
    const mjtNum *p = data->xpos + 3 * body, *r = data->xmat + 9 * body, *v = data->qvel + model->jnt_dofadr[model->body_jntadr[body]];
    const double up = (low + high) / 2;  // 몸의 원점은 밑면의 가운데다
    seen.x_axis = {r[0], r[3], r[6]}, seen.z_axis = {r[2], r[5], r[8]};
    seen.center = {p[0] + up * r[2], p[1] + up * r[5], p[2] + up * r[8]};
    seen.spin = {r[0] * v[3] + r[1] * v[4] + r[2] * v[5], r[3] * v[3] + r[4] * v[4] + r[5] * v[5], r[6] * v[3] + r[7] * v[4] + r[8] * v[5]};  // 자유 관절의 도는 빠르기는 물건 좌표다
    const Vector3 arm{up * r[2], up * r[5], up * r[8]};
    seen.velocity = {v[0] + seen.spin.y * arm.z - seen.spin.z * arm.y, v[1] + seen.spin.z * arm.x - seen.spin.x * arm.z, v[2] + seen.spin.x * arm.y - seen.spin.y * arm.x};
    seen.mass = model->body_mass[body];
    bodies[body] = &(now[one.name] = seen);
  }
  for (int i = 0; i < data->ncon; ++i) {
    int a = model->geom_bodyid[data->contact[i].geom1], b = model->geom_bodyid[data->contact[i].geom2];
    if (bodies.contains(b)) std::swap(a, b);
    if (const char* name = mj_id2name(model, mjOBJ_BODY, b); bodies.contains(a) && name != nullptr && std::string(name).ends_with("_finger")) bodies[a]->touching.emplace_back(name);
  }
  const std::lock_guard lock(mutex_);
  seen_ = std::move(now);
}

std::vector<float> ItemTruth::see(const std::string& item, const HandView& hand, double left) const {
  Seen seen;
  {
    const std::lock_guard lock(mutex_);
    const auto at = seen_.find(item);
    if (at == seen_.end()) return {};
    seen = at->second;
  }
  std::vector<float> out;
  const auto add = [&out](const Vector3& v, double by = 1.0) { for (const double value : {v.x, v.y, v.z}) out.push_back(static_cast<float>(value * by)); };
  const auto at = hand.from_world(seen.center);
  add(hand.in_hand({at.x - hand.tip.x, at.y - hand.tip.y, at.z - hand.tip.z}));
  add(hand.in_hand(hand.turn_from_world(seen.z_axis)));
  add(hand.in_hand(hand.turn_from_world(seen.x_axis)), seen.round ? 0.0 : 1.0);  // 둥근 것의 x 축은 뜻이 없다
  add(at), add(hand.turn_from_world(seen.velocity));
  add(hand.mirror.spin(math::rotate(math::conjugate(hand.world_from_body.rotation), seen.spin)), 0.1);
  constexpr double kFriction = 0.9;  // 손가락과의 마찰 (벨트 줄에서는 손가락의 값이 이긴다)
  for (const double value : {seen.half[0], seen.half[1], seen.half[2], seen.mass, kFriction, seen.round ? 0.0 : 1.0}) out.push_back(static_cast<float>(value));
  for (const std::string finger : {hand.mirror.flips() ? "right" : "left", hand.mirror.flips() ? "left" : "right"}) {
    const auto name = "openarm_" + hand.side + "_" + finger + "_finger";
    out.push_back(std::any_of(seen.touching.begin(), seen.touching.end(), [&](const auto& body) { return body.ends_with(name); }) ? 1.0F : 0.0F);
  }
  out.push_back(0.0F);  // carried_for: 든 뒤에는 정책이 안 돈다
  out.push_back(static_cast<float>(left));
  return out;
}

}  // namespace openarm_recycling
