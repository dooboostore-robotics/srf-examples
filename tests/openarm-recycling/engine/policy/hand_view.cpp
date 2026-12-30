#include "engine/policy/hand_view.hpp"

#include "srf_engine/math.hpp"

namespace openarm_recycling {

namespace math = srf_engine::math;
using srf_engine::msgs::Vector3;

Vector3 HandView::in_hand(const Vector3& v) const {
  const auto along = [&](const Vector3& axis) { return v.x * axis.x + v.y * axis.y + v.z * axis.z; };
  return {along(axes[0]), along(axes[1]), along(axes[2])};
}

Vector3 HandView::from_world(const Vector3& p) const { return mirror.vector(math::apply(math::inverse(world_from_body), p)); }

Vector3 HandView::turn_from_world(const Vector3& v) const { return mirror.vector(math::rotate(math::conjugate(world_from_body.rotation), v)); }

}  // namespace openarm_recycling
