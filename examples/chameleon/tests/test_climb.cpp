// The walk over steps by itself: where the feet and the body go, with the map of the floor as it is. No simulator, no camera
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>

#include "engine/walk/legs_apart.hpp"
#include "test_framework.hpp"

using namespace chameleon;

namespace {
constexpr double kStep = 0.10, kTread = 0.40;  // m: what the README promises

// From so many places in front of it: the first foot comes to another place before the edge each time. floor: m high, x m behind the edge
void gets_over(const char* name, double length, const std::function<double(double)>& floor) {
  std::stringstream text;
  text << std::ifstream(CHAMELEON_ROOT "/configs/robots/chameleon_description/urdf/chameleon.urdf").rdbuf();
  const auto urdf = srf_engine::parse_urdf(text.str());
  const std::array<Leg, 4> legs{Leg(urdf, "FL"), Leg(urdf, "FR"), Leg(urdf, "RL"), Leg(urdf, "RR")};
  double trunk = 0.0, slowest = 0.0, seconds = 0.0;
  for (const auto& link : urdf.links) trunk += link.mass * 9.81;
  for (const auto& leg : legs) trunk -= leg.weight({})[0];
  for (int start = 0; start < 16; ++start) {
    const double edge = 0.45 + 0.01 * start, turned = std::tan((start % 4 - 1.5) * 0.06);
    const Floor at = [&](double x, double y) { return std::optional<double>(floor(x + y * turned - edge)); };
    Gait gait(legs);
    gait.stand(GaitOptions{});
    Climb climb(legs, trunk, legs_apart(text.str(), {{"chameleon_description", CHAMELEON_ROOT "/configs/robots/chameleon_description"}}));
    climb.begin({}, 0.1235, gait.feet(0.1235));
    double time = 0.0;
    for (; climb.pose().x < edge + length && climb.stuck().empty() && time < 240.0; time += 0.01) {
      auto feet = climb.places();  // on the floor they stop
      for (std::size_t i = 0; i < 4; ++i) feet[i][2] = std::max(climb.places()[i][2], *at(climb.places()[i][0], climb.places()[i][1]));
      climb.feel(feet, climb.pose());
      const auto began = std::chrono::steady_clock::now();
      climb.advance(0.01, {0.1, 0.0, 0.0}, at);
      slowest = std::max(slowest, std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count());
    }
    if (climb.pose().x < edge + length) std::printf("  %s: %s %.2f m behind the edge, from %.2f m\n", name, climb.stuck().c_str(), climb.pose().x - edge, edge);
    CHECK(climb.pose().x >= edge + length);
    seconds = std::max(seconds, time);
  }
  std::printf("  %s: at most %.0f s, the slowest cycle %.1f ms\n", name, seconds, slowest * 1e3);
}
}  // namespace

SRF_TEST(it_gets_up_a_step_from_everywhere) { gets_over("up", 0.55, [](double x) { return x > 0.0 ? kStep : 0.0; }); }
SRF_TEST(it_gets_down_a_step_from_everywhere) { gets_over("down", 0.55, [](double x) { return x > 0.0 ? -kStep : 0.0; }); }
SRF_TEST(it_gets_over_a_rail_from_everywhere) { gets_over("rail", 0.55, [](double x) { return x > 0.0 && x < 0.04 ? kStep : 0.0; }); }
SRF_TEST(it_gets_up_stairs_from_everywhere) { gets_over("stairs", 2.0 * kTread + 0.5, [](double x) { return x < 0.0 ? 0.0 : kStep * std::min(3.0, std::floor(x / kTread) + 1.0); }); }
