// The legs and the walk without a simulator: does the solver agree with the arm, does every step stay within reach and slow enough for the motors, does the body stay over the feet
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

#include "engine/hardware/legs.hpp"
#include "engine/walk/gait.hpp"
#include "test_framework.hpp"

using namespace chameleon;

namespace {
std::array<Leg, 4> legs() {
  std::stringstream text;
  text << std::ifstream(CHAMELEON_ROOT "/configs/robots/chameleon_description/urdf/chameleon.urdf").rdbuf();
  const auto urdf = srf_engine::parse_urdf(text.str());
  return {Leg(urdf, "FL"), Leg(urdf, "FR"), Leg(urdf, "RL"), Leg(urdf, "RR")};
}
constexpr double kStanding = 0.1235, kSitting = 0.06, kMotorSpeed = 4.8;

constexpr double kMiddle = 0.11;  // m, of the weight above the floor
// How far the weight is inside the feet that stand on the floor (m, negative: outside). pushed: where the speeding up and slowing down of the body throws it
double margin(const std::array<Point, 4>& feet, const std::array<double, 2>& pushed) {
  double least = 1e9;
  const std::array<std::size_t, 4> around{0, 2, 3, 1};
  std::vector<Point> down;
  for (const auto i : around)
    if (feet[i][2] < -kStanding + 0.001) down.push_back(feet[i]);
  for (std::size_t i = 0; i < down.size(); ++i) {
    auto a = down[i], b = down[(i + 1) % down.size()];
    for (std::size_t k = 0; k < 2; ++k) a[k] -= pushed[k], b[k] -= pushed[k];
    least = std::min(least, (a[0] * b[1] - a[1] * b[0]) / std::hypot(b[0] - a[0], b[1] - a[1]));
  }
  return least;
}
}  // namespace

SRF_TEST(a_solved_leg_has_its_tip_where_it_was_asked) {
  const auto all = legs();
  double worst = 0.0;
  for (const auto& leg : all)
    for (double height = kSitting; height <= kStanding; height += 0.005) {
      const auto asked = leg.at(GaitOptions{}.radius, -height);
      const auto joints = leg.solve(asked);
      CHECK(joints.has_value());
      if (!joints) continue;
      const auto tip = leg.tip(*joints);
      worst = std::max(worst, std::hypot(tip[0] - asked[0], tip[1] - asked[1], tip[2] - asked[2]));
    }
  CHECK(worst < 1e-9);
  const auto standing = *all[0].solve(all[0].at(GaitOptions{}.radius, -kStanding));
  std::printf("  standing: %.4f %.4f %.4f %.4f\n", standing[0], standing[1], standing[2], standing[3]);
  CHECK(!all[0].solve(all[0].at(0.6, -kStanding)).has_value());
}

SRF_TEST(the_feet_share_the_weight_and_the_one_in_the_air_has_none) {
  const auto all = legs();
  Gait gait(all);
  gait.stand({});
  for (const double load : gait.loads()) CHECK(std::abs(load - 0.25) < 1e-6);
  auto last = gait.loads();
  double jump = 0.0;
  for (int i = 0; i < 2000; ++i) {
    gait.advance(0.01, i < 1500 ? Velocity{1, 0, 0.1} : Velocity{}, {});
    const auto loads = gait.loads();
    const auto feet = gait.feet(0.0);
    double sum = 0.0, x = 0.0, y = 0.0;
    for (std::size_t k = 0; k < 4; ++k) {
      sum += loads[k], x += loads[k] * feet[k][0], y += loads[k] * feet[k][1], jump = std::max(jump, std::abs(loads[k] - last[k]));
      if (feet[k][2] > 0.001) CHECK(loads[k] < 1e-9);
    }
    CHECK(std::abs(sum - 1.0) < 1e-9 && std::abs(x) < 1e-9 && std::abs(y) < 1e-9);
    last = loads;
  }
  CHECK(jump < 0.05);
  const auto joints = *all[1].solve(all[1].at(0.13, -kStanding));
  const auto lift = all[1].lift(joints);
  for (std::size_t i = 0; i < 4; ++i) {
    auto more = joints;
    more[i] += 1e-6;
    CHECK(std::abs((all[1].tip(more)[2] - all[1].tip(joints)[2]) / 1e-6 - lift[i]) < 1e-5);
  }
}

SRF_TEST(the_walk_stays_within_reach_and_over_its_feet_and_comes_back_to_stand) {  // wide and narrow
  const auto all = legs();
  for (const double toward : {GaitOptions{}.toward, kNarrow}) {
  GaitOptions options;
  options.toward = toward;
  const double top = Gait::top_speed(options);
  for (const auto& wanted : {Velocity{1, 0, 0}, Velocity{-1, 0, 0}, Velocity{0, 1, 0}, Velocity{1, 1, 0}, Velocity{1, -1, 0}, Velocity{-1, 1, 0}, Velocity{-1, -1, 0}, Velocity{0, 0, 1}, Velocity{0, 0, -1}, Velocity{0.5, 0.3, 0.5}}) {
    Gait gait(all);
    gait.stand(options);
    std::array<Angles, 4> last{};
    bool out_of_reach = false;
    double fastest = 0.0, least = 1e9;
    Place before, before_that;
    for (int i = 0; i < 6000; ++i) {
      gait.advance(0.01, i < 4000 ? wanted : Velocity{}, options);
      const auto feet = gait.feet(kStanding);
      const auto now = gait.place();
      const double x = (now.x - 2.0 * before.x + before_that.x) / 1e-4, y = (now.y - 2.0 * before.y + before_that.y) / 1e-4, c = std::cos(now.yaw), s = std::sin(now.yaw);
      before_that = before, before = now;
      least = std::min(least, margin(feet, {-kMiddle / 9.81 * (c * x + s * y), -kMiddle / 9.81 * (-s * x + c * y)}));
      for (std::size_t leg = 0; leg < 4; ++leg) {
        const auto joints = all[leg].solve(feet[leg]);
        if (!joints) { out_of_reach = true; continue; }
        for (std::size_t k = 0; k < 4 && i > 0; ++k) fastest = std::max(fastest, std::abs((*joints)[k] - last[leg][k]) / 0.01);
        last[leg] = *joints;
      }
    }
    const auto place = gait.place();
    std::printf("  (%.1f %.1f %.1f): went %.2f %.2f m %.2f rad, fastest joint %.1f rad/s, at least %.1f cm inside the feet\n", wanted.x, wanted.y, wanted.yaw, place.x, place.y, place.yaw, fastest, least * 100);
    CHECK(!out_of_reach && fastest < kMotorSpeed && least > 0.005);
    CHECK(gait.standing());
    if (wanted.yaw == 0.0) CHECK(std::abs(std::hypot(place.x, place.y) - top * 39.75) < 0.05);
  }
  }
}

SRF_TEST(the_feet_go_to_new_places_one_by_one_when_it_gets_narrow) {
  const auto all = legs();
  Gait gait(all);
  GaitOptions options;
  gait.stand(options);
  options.toward = kNarrow;
  double least = 1e9;
  for (int i = 0; i < 1000; ++i) gait.advance(0.01, {}, options), least = std::min(least, margin(gait.feet(kStanding), {0.0, 0.0}));
  const auto feet = gait.feet(kStanding);
  std::printf("  the feet: %.1f cm to the side, %.1f cm ahead, at least %.1f cm inside them on the way\n", feet[0][1] * 100, feet[0][0] * 100, least * 100);
  CHECK(gait.standing() && std::abs(feet[0][1] - 0.144) < 0.005 && std::abs(feet[3][1] + 0.144) < 0.005 && least > 0.005);
}

SRF_TEST(the_feet_share_the_weight_also_when_it_goes_from_two_feet_at_a_time_to_one) {
  double least = 1e9, most = 0.0;
  for (int way = 0; way < 100; ++way) {  // ahead, aside and around, faster and slower
    const Velocity wanted{0.1 * std::cos(way), 0.1 * std::sin(way), 0.3 * std::sin(3.0 * way)};
    Gait gait(legs());
    gait.stand({});
    for (int i = 0; i < 600; ++i) {
      gait.advance(0.01, wanted, i / 100 % 2 == 0 ? kPairs : GaitOptions{});
      double sum = 0.0;
      for (const double share : gait.loads()) sum += share;
      least = std::min(least, sum), most = std::max(most, sum);
    }
  }
  std::printf("  all four together: %.3f ... %.3f of the weight\n", least, most);
  CHECK(least > 0.95 && most < 1.3);
}

// One foot at a time a foot stays where it is for more than a second. Is the body still as fast as with two, the feet behind come under the plate and the hands hit it
SRF_TEST(no_foot_stays_behind_when_it_slows_down_from_two_feet_at_a_time_to_one) {
  const auto all = legs();
  const auto furthest = [&](int fast, int of) {  // parts of the time
    double most = 0.0;
    for (int way = 0; way < 100; ++way) {
      const double x = std::cos(way), y = std::sin(way), yaw = std::sin(3.0 * way);
      Gait gait(all);
      gait.stand({});
      for (int i = 0; i < 1000; ++i) {
        const bool slow = i / 200 % of >= fast;
        gait.advance(0.01, slow ? Velocity{0.03 * x, 0.03 * y, 0.03 * yaw} : Velocity{0.2 * x, 0.2 * y, 0.5 * yaw}, slow ? GaitOptions{} : kPairs);
        const auto feet = gait.feet(kStanding);
        for (std::size_t leg = 0; leg < 4; ++leg) {
          const auto home = all[leg].at(GaitOptions{}.radius, 0.0);
          most = std::max(most, std::hypot(feet[leg][0] - home[0], feet[leg][1] - home[1]));
        }
      }
    }
    return most;
  };
  const double two = furthest(1, 1), one = furthest(0, 1), slowing = furthest(1, 2);
  std::printf("  a foot is at most %.1f cm from its place with two feet at a time, %.1f cm with one, %.1f cm when it slows down from two to one\n", two * 100, one * 100, slowing * 100);
  CHECK(slowing < std::max(two, one) + 0.01);
}

namespace {
// A board whose motors push against something that does not give way
struct StillBoard final : LegBoard {
  using LegBoard::LegBoard;
  Motors motors() const override { return still; }
  void send(const Targets& targets) override {
    told = targets;
    for (std::size_t i = 0; i < kMotors; ++i) {
      for (double t = 0.0; t < 0.02 - 1e-9; t += MotorAhead::kStep) plans[i].go(targets[i], MotorAhead::kStep);
      still[i].current = std::clamp(kStiffness * plans[i].place, -kMostTorque, kMostTorque) / 1.8;
    }
  }
  void send_torque(bool) override {}
  void beep(int, int) override {}
  std::optional<srf_engine::msgs::Imu> consume_imu() override { return std::nullopt; }
  double battery() const override { return 12.0; }
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  bool is_connected() const override { return true; }
  void e_stop(srf_engine::hardware::EStop) override {}
  void e_stop_reset() override {}
  std::optional<srf_engine::hardware::EStop> e_stop_level() const override { return std::nullopt; }
  Motors still{};
  std::array<Plan, kMotors> plans{};
  Targets told{};
};
}  // namespace

SRF_TEST(a_board_is_never_told_to_give_more_than_it_can) {
  std::stringstream text;
  text << std::ifstream(CHAMELEON_ROOT "/configs/robots/chameleon_description/urdf/chameleon.urdf").rdbuf();
  StillBoard left("left", {"FL", "RL"}), right("right", {"FR", "RR"});
  for (auto* board : {&left, &right})
    for (std::size_t i = 0; i < LegBoard::kMotors; ++i) board->still[i].position = board->plans[i].place = 0.0;
  Legs legs(left, right, srf_engine::parse_urdf(text.str()));
  // All eight joints. They push by how far they are off: 19 N m/rad
  const auto takes = [&](double off) {
    Legs::Targets targets{};
    for (std::size_t i = 0; i < LegBoard::kMotors; ++i) targets[0][i] = i % LegBoard::kPerLeg < 4 ? off : 0.0;
    double most = 0.0;
    for (int n = 0; n < 200; ++n) {
      legs.write(targets, 0.02 * n);
      double now = kIdleAmperes;
      for (std::size_t i = 0; i < LegBoard::kMotors; ++i)
        if (i % LegBoard::kPerLeg < 4) now += amperes(1.8 * left.still[i].current, 0.0);
      most = std::max(most, now);
    }
    std::printf("  targets %.2f rad off: told %.3f rad, at most %.2f A\n", off, left.told[0], most);
    return most;
  };
  CHECK(takes(0.05) < 2.0 && left.told[0] == 0.05 && legs.eased() == 1.0);  // that is fine: as it was told
  CHECK(takes(0.6) < kBoardAmperes && left.told[0] < 0.2 && legs.eased() < 1.0);  // 15 A, if they were let
}
