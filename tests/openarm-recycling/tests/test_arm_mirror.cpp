// 거울로 본 오른팔이 왼팔과 같은가: 두 번 하면 처음 것, 손의 축은 오른손 꼴 그대로, 도는 빠르기는 거울 속의 것과 맞는다
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "engine/policy/hand_view.hpp"

using namespace openarm_recycling;
using srf_engine::msgs::Vector3;

namespace {
void check(bool ok, const char* what) {
  if (!ok) std::fprintf(stderr, "failed: %s\n", what), std::exit(1);
}
Vector3 cross(const Vector3& a, const Vector3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
bool same(const Vector3& a, const Vector3& b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y) + std::abs(a.z - b.z) < 1e-12; }
}  // namespace

int main() {
  const ArmMirror right(true), left(false);
  const srf_manipulation::Joints q{0.1, -0.2, 0.3, 0.4, 0.5, -0.6, 0.7};
  check(right.joints(right.joints(q)) == q && left.joints(q) == q, "twice is the first again, and the left arm stays");
  check(right.joints(q)[3] == 0.4 && right.joints(q)[5] == 0.6, "only the elbow turns the same way on both arms");
  const Vector3 x{0.0, 0.6, 0.8}, y{1.0, 0.0, 0.0}, z = cross(x, y);
  check(same(cross(right.hand_axis(x, 0), right.hand_axis(y, 1)), right.hand_axis(z, 2)), "the axes of a hand in the mirror are those of a hand");
  const Vector3 spin{0.3, -1.0, 2.0}, at{0.5, 0.2, -0.4};
  check(same(cross(right.spin(spin), right.vector(at)), right.vector(cross(spin, at))), "what turns in the mirror moves as the mirror shows it");
  HandView hand{right, {{1.0, 2.0, 3.0}, {0.0, 0.0, 0.0, 1.0}}, "right", {}, {x, y, z}};
  check(same(hand.from_world({1.5, 2.2, 3.1}), {0.5, -0.2, 0.1}), "a point of the world as the mirrored body has it");
  check(same(hand.in_hand(x), {1.0, 0.0, 0.0}), "an arrow in the axes of the hand");
  std::puts("ok");
}
