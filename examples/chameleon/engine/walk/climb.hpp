#pragma once
// The walk over steps, edges and things on the floor: one foot at a time, each to a place that is flat enough, over what is between. The weight is over the other three feet before a foot leaves the floor,
// so the chameleon may stop at any moment. The body goes up and down with the feet and leans with them by half
// Where nobody has seen the floor it does not step: first it stands, lifts the body and looks ahead and down
// A foot feels for the floor: it goes on down until it does not get further, and only then the weight comes onto it. When there is nothing it goes back, and it takes another place
// Only where the feet and the body shall be: no motors, no time source (tests/test_climb.cpp). Its frame: x, y, z of the floor where it began
#include <array>
#include <functional>
#include <optional>
#include <queue>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "engine/walk/gait.hpp"

namespace chameleon {

using Floor = std::function<std::optional<double>(double x, double y)>;  // m, how high it is there. Empty: nobody has seen it

struct Pose { double x = 0.0, y = 0.0, z = 0.0, roll = 0.0, pitch = 0.0, yaw = 0.0; };  // of the plate

class Climb {
 public:
  using Apart = std::function<bool(const std::array<Angles, 4>& joints, bool strict)>;  // the legs touch neither each other nor the body. strict: and come not near to it
  explicit Climb(const std::array<Leg, 4>& legs, double trunk, Apart apart = {}) : legs_(legs), trunk_(trunk), apart_(std::move(apart)) {}  // trunk: N, the weight without the legs

  void begin(const Place& at, double height, const std::array<Point, 4>& feet);  // feet: in base_link, all on the floor, the plate level
  void advance(double dt, const Velocity& wanted, const Floor& floor);  // wanted 0: the foot in the air goes down, then it stands where it is
  void feel(const std::array<Point, 4>& feet, const Pose& plate) { felt_ = feet, really_ = plate; }  // in its frame: where the feet really are, from the joints, and how high and tilted the plate. Every cycle
  void finish(double height) { finishes_ = height; }  // m, of the plate: on an even floor the feet go back to their places and the body to the middle, as Gait stands. Then done()
  [[nodiscard]] bool finishing() const { return finishes_ > 0.0; }
  [[nodiscard]] bool done() const { return done_; }
  [[nodiscard]] double off() const;
  [[nodiscard]] bool standing() const { return phase_ == Phase::Stand || phase_ == Phase::Look; }
  [[nodiscard]] const std::string& stuck() const { return stuck_; }  // why it does not go on although it shall. Empty: it goes on
  [[nodiscard]] const Pose& pose() const { return pose_; }
  [[nodiscard]] const std::array<Point, 4>& places() const { return feet_; }  // of the feet, on the floor
  [[nodiscard]] std::array<Point, 4> feet() const;  // in base_link
  [[nodiscard]] std::array<double, 4> loads() const;  // as Gait::loads()

 private:
  enum class Phase { Stand, Lean, Swing, Touch, Look };
  // How a pair of feet stands. Even: as on a flat floor. Slim: near the middle. Staggered: one foot near to the other pair and wide, the other far from it: these three carry the chameleon while a foot of the other pair
  // reaches over a thing. Found by a search over all placements for the thickest rail it gets over: 4 cm with even pairs, 12 cm so
  enum class Stance { Even, Slim, Staggered };
  struct Stand { Stance stance; std::size_t across; };  // across: 1 = in y, 0 = in x, when it goes sideways
  struct Plan { Point to{}; double top = 0.0; Pose lean; };
  [[nodiscard]] Point seen(const Pose& from, const Point& point) const;  // in base_link
  [[nodiscard]] Place ahead(double way, const Velocity& wanted) const;   // m, from middle_
  [[nodiscard]] Point home(std::size_t leg, const Place& at, Stand stand = {Stance::Even, 1}) const;      // where the foot stands on a flat floor
  [[nodiscard]] std::optional<Point> spot(std::size_t leg, const Place& at, Stand stand, const Floor& floor) const;
  [[nodiscard]] std::optional<Plan> plan(std::size_t leg, const Point& to, const std::array<Point, 4>& feet, const Place& then, const Floor& floor) const;
  [[nodiscard]] std::optional<Pose> fit(Pose body, const std::array<Point, 4>& feet, const std::vector<Point>& also, std::optional<std::size_t> lifted, const Floor& floor) const;
  [[nodiscard]] std::optional<double> flat(double x, double y, const Floor& floor) const;  // how high it is where a foot may stand
  [[nodiscard]] std::optional<Pose> posture(const std::array<Point, 4>& feet, const std::vector<Point>& also, std::optional<std::size_t> lifted, const Place& near, const Floor& floor) const;
  [[nodiscard]] std::optional<std::array<std::array<double, 2>, 2>> swung(const Pose& body, const std::array<Point, 4>& feet, const std::vector<Point>& also, std::optional<std::size_t> lifted) const;
  double hold(Pose& body, const std::array<double, 2>& weight, const std::array<Point, 4>& feet, std::optional<std::size_t> lifted) const;
  [[nodiscard]] bool settle(Pose& body, const std::array<Point, 4>& feet, const std::vector<Point>& also, std::optional<std::size_t> lifted) const;
  [[nodiscard]] double inside(double& x, double& y, const std::array<Point, 4>& feet, std::optional<std::size_t> lifted) const;  // m: how far it had to go
  [[nodiscard]] bool carried(const Pose& body, const std::array<Point, 4>& feet, const std::array<Angles, 4>& joints, std::size_t lifted) const;  // by the motors
  [[nodiscard]] std::optional<Point> balance(const Pose& body, const std::array<Point, 4>& feet) const;  // the centre of all weight
  struct Step { std::size_t leg; Place at; Stand stand; Place then; };  // at: the place of the chameleon the foot steps for. then: where the chameleon is after it
  struct Node { std::array<Point, 4> feet; std::array<double, 2> way; std::array<Stance, 2> stance; double cost; std::size_t from; std::vector<Step> steps; };  // way: m, of each pair from middle_. steps: how it came from the node before
  struct Next { double least; std::size_t from, pair; int to; Stance stance; bool operator<(const Next& other) const { return least > other.least; } };
  struct Thoughts {
    Velocity wanted;
    std::array<std::array<std::size_t, 2>, 2> pairs{{{2, 3}, {0, 1}}};  // sideways: {0, 2}, {1, 3}
    std::vector<Node> nodes;
    std::priority_queue<Next> open;
    std::set<std::array<int, 4>> been;
    std::optional<std::size_t> edge;  // the furthest one from which on nobody has seen the floor
    int tries = 0;
    std::optional<std::vector<Step>> found;  // all of them, up to there
  };
  void think(const Velocity& wanted, const Floor& floor);
  void grow(std::size_t from, const Floor& floor);
  [[nodiscard]] double skew(const Floor& floor) const;  // rad
  bool search(const Floor& floor);
  [[nodiscard]] std::vector<Step> steps(std::size_t to) const;
  void go(const Floor& floor);
  void take_feet();
  void give_way(double dt);
  [[nodiscard]] std::optional<Plan> firm(std::size_t leg, const Point& to, const Place& then, const Floor& floor);
  bool tidy(const Floor& floor);  // false: no foot has to go, or none can
  void decide(const Velocity& wanted, const Floor& floor);
  [[nodiscard]] bool free(std::size_t leg, const Pose& body, const Point& foot, const Floor& floor) const;  // it reaches there, and no part of it touches a thing
  [[nodiscard]] static Pose between(const Pose& from, const Pose& to, double t);
  [[nodiscard]] bool above(const Pose& body, const Floor& floor) const;
  [[nodiscard]] std::vector<Pose> route(const Pose& to, const Floor& floor) const;
  void lean(const Pose& to, const Floor& floor);
  void swing();
  [[nodiscard]] Point swings(double t) const;
  void go_to(const Pose& to);
  bool look(const Floor& floor);  // false: it has looked, or cannot
  void land(double height, const Velocity& wanted, const Floor& floor);

  const std::array<Leg, 4> legs_;
  const double trunk_;
  const Apart apart_;
  bool strict_ = true;           // it plans with more room than it needs, because a foot comes down 1 to 2 cm beside its place. Not: for a step it has decided on, and when there is no other way
  double inside_ = 0.03;         // m, what strict_ asks of the weight
  bool tidies_ = false, tidied_ = false;  // it puts its feet as on a flat floor, and it has done so since it last found a way
  std::array<Point, 4> feet_{};
  Place middle_;  // what the feet are around
  Pose pose_, from_, to_, really_;
  std::vector<Pose> then_;       // where the body goes after that, the next one last
  Plan plan_;
  Point start_{};
  std::array<Point, 4> felt_{};
  bool returns_ = false;         // the foot found nothing and goes back
  std::vector<Step> way_;        // the steps that are to come, the next one last. They are kept: thinking again after each of them, it lost the way over a rail that it had found
  Step step_{};                  // the one it is at
  int again_ = 0;                // how often it has leant anew for it
  Velocity going_;               // what they are for
  std::optional<Thoughts> thoughts_;  // while it looks for the next step
  std::vector<Point> nothing_;   // where a foot found no floor
  Phase phase_ = Phase::Stand;
  std::size_t leg_ = 1;
  double time_ = 0.0, lasts_ = 1.0, down_ = 0.0, waits_ = 0.0;
  double lowest_ = 0.0, still_ = 0.0;  // m, s: how low the foot that feels is, and for how long it is not lower
  double leant_ = 0.0;
  std::array<double, 4> gave_{1.0, 1.0, 1.0, 1.0};
  mutable bool unseen_ = false;  // plan(): a place would have been near enough, but nobody has seen it
  int looked_ = 0;               // how often it has looked since the last step: ahead, then down. Before the first step it looks ahead in any case
  bool begins_ = false;
  double finishes_ = 0.0;
  bool done_ = false;
  std::string stuck_;  // "foothold": none is near enough. "unseen": nobody knows
};

}  // namespace chameleon
