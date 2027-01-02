#pragma once
// The walk, one of two:
//   one foot at a time, on each side the one behind before the one ahead (forward: RL, FL, RR, FR). Before a foot leaves the floor the body leans over the other three, so the chameleon stands at every moment
//   two at a time, one corner and the one across from it, as a dog trots. The body is over the line between the other two and would fall to a side, but the next two are down before it does. More than twice as fast
// Only where the feet and the body shall be: no motors, no time source (tests/test_walk.cpp)
#include <array>

#include "engine/walk/leg.hpp"

namespace chameleon {

struct Velocity { double x = 0.0, y = 0.0, yaw = 0.0; };  // m/s, rad/s, of the body
struct Place { double x = 0.0, y = 0.0, yaw = 0.0; };     // on the floor

constexpr double kNarrow = 1.35;  // rad, GaitOptions::toward: the feet ahead and behind like those of a horse. Straight ahead (pi/2) the hands meet the body when it turns while it walks

constexpr double kShortestStep = 0.02, kLongestStep = 0.10;  // m. At 12 cm the body rocks by 5 to 7 degrees and it is no faster

struct GaitOptions {
  double step_time = 0.41;    // s, for one foot: first the body leans away from it, then it is in the air
  double swing = 0.64;        // the share of step_time in the air
  double step_length = 0.06;  // m, the longest step. With step_time it is the top speed: step_length / (4 step_time). Found by search: longer steps need faster motors, a longer lean throws the body about (tests/test_walk.cpp checks both)
  double lift = 0.033;        // m, how high a foot goes
  double lean = 0.017;        // m, how far the body leans away from the foot that leaves the floor
  double radius = 0.145;      // m, how far out from joint1 a foot stands
  double toward = 0.7853982;  // rad, and where to: to the corner of the body. Up to kNarrow the chameleon gets narrower and stands nearly as well
  bool pairs = false;         // two feet at a time, one corner and the one across from it
  double ahead = 0.0075;      // m, how far in front of the middle the weight is. Only two feet feel it
};

constexpr GaitOptions kPairs{.step_time = 0.20, .swing = 0.9, .step_length = kLongestStep, .lift = 0.02, .pairs = true};  // found in the simulator. The track there and back twice: 297 s with steps of 5 cm, 222 with 8, 212 with 10

class Gait {
 public:
  explicit Gait(const std::array<Leg, 4>& legs) : legs_(legs) {}

  void stand(const GaitOptions& options);  // all feet at their places, the body in the middle. The place on the floor stays
  void advance(double dt, const Velocity& wanted, const GaitOptions& asked);  // wanted 0: the feet go back to their places, then it stands. New places (options): it steps to them, also when it stands
  [[nodiscard]] bool standing() const { return leg_ < 0 && turned_; }
  [[nodiscard]] std::array<Point, 4> feet(double height) const;  // in base_link. height: of the plate above the floor
  [[nodiscard]] std::array<double, 4> loads() const;  // the share of the weight on each foot. 0: in the air. Together 1
  [[nodiscard]] static std::array<double, 4> share(const std::array<Point, 4>& feet, const std::array<double, 4>& give);  // of the weight over the middle of the body. give: 1 … 0, how much a foot may carry
  [[nodiscard]] bool pairs() const { return pairs_; }
  [[nodiscard]] Place place() const;         // of the body, where it leans included
  [[nodiscard]] Velocity velocity() const { return moving_; }  // of place(), seen from the body
  [[nodiscard]] static double top_speed(const GaitOptions& options) { return options.step_length / ((options.pairs ? 2.0 : 4.0) * options.step_time); }

 private:
  using Spot = std::array<double, 2>;
  [[nodiscard]] Spot home(std::size_t leg, const Place& from, const GaitOptions& options) const;  // on the floor
  [[nodiscard]] Place ahead(double seconds) const;  // the middle after this time at the speed of now
  void next_leg(const GaitOptions& options);
  [[nodiscard]] bool steps(std::size_t leg) const { return static_cast<int>(leg) == leg_ || (pairs_ && static_cast<int>(3 - leg) == leg_); }

  std::array<Leg, 4> legs_;
  std::array<Spot, 4> feet_{};  // on the floor
  Place middle_;                // goes on evenly; the body is there plus lean_
  Spot lean_{}, lean_from_{}, lean_to_{};
  Velocity speed_, moving_;
  int leg_ = -1, stepped_ = 1;  // leg_: the one that steps, kSettle the body goes back to the middle, -1 stands. stepped_: the last that stepped
  double phase_ = 0.0, leant_ = 0.0;  // leant_: 0 … 1, how much of the lean is done
  GaitOptions step_;    // the one that goes on keeps what it began with
  bool pairs_ = false;  // and the foot across from leg_
  std::array<double, 4> gave_{1.0, 1.0, 1.0, 1.0};  // loads(): when this step began
  std::array<Spot, 4> swing_from_{};
  double lifted_ = 0.0;
  double toward_ = GaitOptions{}.toward;  // on its way to the one of the options: all at once, the body would not be over its feet
  bool turned_ = true;
};

}  // namespace chameleon
