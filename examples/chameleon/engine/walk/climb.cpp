#include <cstdio>
#include "engine/walk/climb.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <tuple>
#include <numbers>
#include <utility>

#include "engine/hardware/amperes.hpp"
#include "srf_engine/math.hpp"

namespace chameleon {

namespace {
constexpr std::array<std::size_t, 4> kForward{3, 2, 0, 1};  // the foot that steps after FL, FR, RL, RR
constexpr double kHeight = 0.15;                     // m, of the plate above the feet. Higher than on a flat floor: what it goes over is under it
constexpr double kRadius = GaitOptions{}.radius;     // m
constexpr double kStride = 0.32, kGrid = 0.01;     // m, of two feet in one go, and how finely it looks for it
constexpr double kBeside = 0.18, kSquare = 0.15;     // m, rad: where it looks for an edge left and right, and so much it turns to stand square to it
constexpr double kAside = 0.02;                     // m, so far beside its place a foot looks for an even one
constexpr double kLift = 0.03;                       // m, over the highest thing on the way
constexpr double kInside = 0.03, kInsideThen = 0.02;                   // m, the weight inside the triangle of the three feet: one of them that comes down 1 to 2 cm beside its place, and the legs that bend more when only three carry
constexpr std::array<double, 3> kFirm{0.06, 0.045, kInside};  // m, the same for the step it takes: the first that there is
constexpr std::array<double, 2> kTakes{2.4, 1.8};    // A, of a board, for what stands: at most, and when it plans. The legs move and push against each other: in the simulator up to 1.6 more
constexpr double kTidy = 0.04;                       // m: a foot further from its place than that goes there when it finds no way
constexpr double kEdge = 0.03, kWall = 0.05;  // m, from the tip: nothing lower, nothing higher. The hand is 6 cm wide to each side, and a foot comes down up to 2 cm beside its place
constexpr double kRough = 0.012;                     // m: this much higher or lower is still the same floor
constexpr double kHands = 0.10;                     // m, from foot to foot: nearer, the hands touch in every posture
constexpr double kLess = 0.01;                      // m, less around the hand when it is not strict: what is remembered of a thing is a square or two thicker than it is
constexpr double kThick = 0.03;                     // m, around the middle of the arm
constexpr double kBelly = -0.054, kClear = 0.015;    // m, the lower plate under the upper one, and what shall be free under it
constexpr double kShift = 0.10, kUp = 0.08, kTilt = 0.35;  // m/s, m/s, rad/s: the body. Faster, and the joints stay 0.2 rad behind
constexpr double kFoot = 0.40, kTurn = 2.5;         // m/s, rad/s: a foot in the air and its joints. The motors turn 4.8 rad/s without a load
constexpr double kBehindIt = 0.03;                  // m: a foot in the air that is so far behind is waited for
constexpr double kFar = 0.60, kBehind = 0.20;       // m, so far it walks in its head before the first step: past a thing with all four feet, two on each side may be a dead end, and so far it goes back for it
constexpr std::array<double, 6> kCarries{0.20, 0.24, 0.28, 0.40, 0.45, 0.50};  // m, from one pair to the other: behind the feet that reach over, and before the place where the feet that follow come down
constexpr double kSlim = 0.10, kStagger = 0.11, kNearFoot = 0.31, kFarFoot = 0.24;  // m: see Stance. Beside the middle, and along the way
constexpr double kApart = 0.34;                     // m, one pair before the other, against how they stand on a flat floor
constexpr double kEager = 3.0;                       // it follows first what has come furthest: a good way soon, not the best one late
constexpr double kAlike = 0.05;                     // m: two ways to stand that differ by less are one for the search
constexpr int kEvery = 4;                             // of kGrid: close behind a thing is the shortest step over it, but from there the other pair may not follow
constexpr int kTries = 4000, kThinks = 3;             // pairs it thinks about for one step, and in one cycle
constexpr double kHome = 0.02;                       // m: a foot this near its place needs no step. It does not come down more exactly than that
constexpr double kLook = 0.7;                        // s, it stands still and looks: the camera speaks five times a second
constexpr std::array<double, 2> kDown{0.2, 0.4};    // rad, the first look and the second
constexpr double kOver = 0.015, kUnder = 0.03, kFeels = 0.06;  // m, m, m/s: from so far over its place down to so far under it a foot feels for the floor
constexpr double kHeld = 0.008, kStill = 0.1, kFalls = 0.002;  // m, s, m: it is on the floor when it is so much higher than it shall be and did not fall so far in that time. Higher alone says nothing: on the way down the joints are centimetres behind
constexpr double kCaught = 0.02;                     // m
constexpr double kSlipped = 0.05;                   // m: a foot that carries is so far from where it shall be. In ordinary steps it is less than 0.02
constexpr double kGives = 0.1;                       // s
constexpr double kThere = 0.01, kWaits = 1.0;        // m, s: the body is there when no foot is further off, and so long it waits for that
constexpr double kAgain = 0.5;                       // s, until it looks for a place again when there was none
constexpr double kQuickest = 0.30;                   // s, a lean and a swing at least
using Two = std::array<int, 2>;
double smooth(double t) { return t * t * (3.0 - 2.0 * t); }
double mix(double a, double b, double t) { return a + (b - a) * t; }
std::size_t across(const Velocity& wanted) { return std::abs(wanted.y) > std::abs(wanted.x) ? 0 : 1; }
}  // namespace

Point Climb::seen(const Pose& from, const Point& point) const {
  const auto at = srf_engine::math::rotate(srf_engine::math::conjugate(srf_engine::math::from_rpy(from.roll, from.pitch, from.yaw)), srf_engine::msgs::Vector3{point[0] - from.x, point[1] - from.y, point[2] - from.z});
  return {at.x, at.y, at.z};
}

void Climb::begin(const Place& at, double height, const std::array<Point, 4>& feet) {
  middle_ = at, pose_ = {at.x, at.y, height, 0.0, 0.0, at.yaw}, phase_ = Phase::Stand, leg_ = 1, leant_ = finishes_ = 0.0, done_ = returns_ = false, begins_ = true, nothing_.clear(), way_.clear(), strict_ = true, tidies_ = tidied_ = false, thoughts_.reset(), looked_ = 0, stuck_.clear();
  const double c = std::cos(at.yaw), s = std::sin(at.yaw);
  for (std::size_t i = 0; i < 4; ++i) feet_[i] = {at.x + c * feet[i][0] - s * feet[i][1], at.y + s * feet[i][0] + c * feet[i][1], height + feet[i][2]};
  felt_ = feet_, really_ = pose_;
}

std::array<Point, 4> Climb::feet() const {
  std::array<Point, 4> out{};
  for (std::size_t i = 0; i < 4; ++i) out[i] = seen(pose_, feet_[i]);
  return out;
}

Place Climb::ahead(double way, const Velocity& wanted) const {  // at the edge of the feet
  const double speed = std::hypot(wanted.x, wanted.y) + std::abs(wanted.yaw) * 0.27;
  if (speed == 0.0) return middle_;
  const double t = way / speed, yaw = middle_.yaw + wanted.yaw * t / 2.0;
  return {middle_.x + (std::cos(yaw) * wanted.x - std::sin(yaw) * wanted.y) * t, middle_.y + (std::sin(yaw) * wanted.x + std::cos(yaw) * wanted.y) * t, middle_.yaw + wanted.yaw * t};
}

std::optional<double> Climb::flat(double x, double y, const Floor& floor) const {
  const auto here = floor(x, y);
  if (!here) return unseen_ = true, std::nullopt;
  for (int i = 0; i < 12; ++i) {
    const double angle = i * std::numbers::pi / 6.0;
    for (double r = kEdge; r < kWall + 0.02; r += 0.02) {  // closer than the thinnest rail is wide
      const auto at = floor(x + std::min(r, kWall) * std::cos(angle), y + std::min(r, kWall) * std::sin(angle));
      if (r == kEdge && !at) return unseen_ = true, std::nullopt;
      if (at && (*at > *here + kRough || (r == kEdge && *at < *here - kRough))) return std::nullopt;
    }
  }
  return here;
}

std::optional<Point> Climb::balance(const Pose& body, const std::array<Point, 4>& feet) const {
  std::array<double, 4> sum{trunk_, 0.0, 0.0, trunk_ * -0.02};
  for (std::size_t i = 0; i < 4; ++i) {
    const auto joints = legs_[i].solve(seen(body, feet[i]));
    if (!joints) return std::nullopt;
    const auto one = legs_[i].weight(*joints);
    for (std::size_t k = 0; k < 4; ++k) sum[k] += one[k];
  }
  const auto at = srf_engine::math::rotate(srf_engine::math::from_rpy(body.roll, body.pitch, body.yaw), srf_engine::msgs::Vector3{sum[1] / sum[0], sum[2] / sum[0], sum[3] / sum[0]});
  return Point{body.x + at.x, body.y + at.y, body.z + at.z};
}

// Where the body shall be: over the feet, as near to `near` as the weight stays inside the three feet that carry, all legs reach, and the lower plate is free of the floor. also: what the lifted foot must reach too
std::optional<Pose> Climb::posture(const std::array<Point, 4>& feet, const std::vector<Point>& also, std::optional<std::size_t> lifted, const Place& near, const Floor& floor) const {
  if (lifted && !also.empty())
    for (std::size_t i = 0; i < 4; ++i)
      if (i != *lifted && std::hypot(feet[i][0] - also.back()[0], feet[i][1] - also.back()[1]) < kHands) return std::nullopt;
  const double c = std::cos(near.yaw), s = std::sin(near.yaw);
  double mean = 0.0, xx = 0.0, yy = 0.0, xz = 0.0, yz = 0.0, mx = 0.0, my = 0.0;
  auto soon = feet;  // the lifted foot between where it was and where it goes
  if (lifted && !also.empty())
    for (std::size_t k = 0; k < 3; ++k) soon[*lifted][k] = (feet[*lifted][k] + also.back()[k]) / 2.0;
  for (const auto& foot : soon) mean += foot[2] / 4.0, mx += foot[0] / 4.0, my += foot[1] / 4.0;
  for (const auto& foot : soon) {
    const double dx = foot[0] - mx, dy = foot[1] - my, x = c * dx + s * dy, y = -s * dx + c * dy, z = foot[2] - mean;
    xx += x * x, yy += y * y, xz += x * z, yz += y * z;
  }
  const double uphill = -std::atan2(xz, xx), side = std::atan2(yz, yy);
  std::vector<std::array<double, 2>> begins{{near.x, near.y}};  // where settle() begins: it ends at the nearest place, and there a part of the leg may still touch something
  if (lifted && !also.empty()) begins.push_back({also.back()[0], also.back()[1]}), begins.push_back({mx, my}), begins.push_back({(feet[*lifted][0] + also.back()[0]) / 2.0, (feet[*lifted][1] + also.back()[1]) / 2.0});
  for (const double nod : {0.0, -0.15, -0.3, 0.15})
    for (const double part : {0.5, 0.0, 1.0, 1.5}) {
      if (part > 0.0 && std::abs(uphill) + std::abs(side) < 0.01) continue;
      for (const double up : {0.03, 0.02, 0.0, -0.03, 0.05, -0.06}) {
        std::vector<Pose> tried;
        for (const auto& [x, y] : begins) {
          Pose body{x, y, mean + kHeight + up, part * side, part * uphill + nod, near.yaw};
          if (!settle(body, feet, also, lifted)) break;
          if (std::ranges::any_of(tried, [&](const Pose& one) { return std::hypot(one.x - body.x, one.y - body.y) < 0.008; })) continue;
          if (const auto good = fit(body, feet, also, lifted, floor)) return good;
          tried.push_back(body);
        }
      }
    }
  return std::nullopt;
}

bool Climb::free(std::size_t leg, const Pose& body, const Point& foot, const Floor& floor) const {
  const double less = strict_ ? 0.0 : kLess;
  const auto joints = legs_[leg].solve(seen(body, foot));
  if (!joints) return false;
  const auto turned = srf_engine::math::from_rpy(body.roll, body.pitch, body.yaw);
  std::array<Point, 2> bones = legs_[leg].bones(*joints);
  for (auto& bone : bones) {
    const auto at = srf_engine::math::rotate(turned, srf_engine::msgs::Vector3{bone[0], bone[1], bone[2]});
    bone = {body.x + at.x, body.y + at.y, body.z + at.z};
  }
  const auto& [elbow, wrist] = bones;
  const auto hits = [&](const Point& from, const Point& to, double t) {
    const Point at{mix(from[0], to[0], t), mix(from[1], to[1], t), mix(from[2], to[2], t)};
    for (const auto& [x, y, z] : {Point{0.0, 0.0, -kThick}, Point{kThick, 0.0, 0.0}, Point{-kThick, 0.0, 0.0}, Point{0.0, kThick, 0.0}, Point{0.0, -kThick, 0.0}})
      if (const auto under = floor(at[0] + x, at[1] + y); under && *under > at[2] + z) return true;
    return false;
  };
  for (const auto& [back, wide] : {std::array<double, 2>{0.02, 0.039}, {0.05, 0.039}, {0.08, 0.064}, {0.095, 0.064}})  // the fingers, and the hand: as in its meshes
    for (const double side : {-1.0, -0.5, 0.0, 0.5, 1.0})
      for (const double front : {-kThick, kThick}) {
        const auto one = legs_[leg].hand(*joints, back, side * (wide - less), front - std::copysign(less, front));
        const auto at = srf_engine::math::rotate(turned, srf_engine::msgs::Vector3{one[0], one[1], one[2]});
        if (const auto under = floor(body.x + at.x, body.y + at.y); under && *under > body.z + at.z) return false;
      }
  return !hits(wrist, elbow, 0.0) && !hits(wrist, elbow, 0.33) && !hits(wrist, elbow, 0.66) && !hits(wrist, elbow, 1.0);
}

// Three legs carry it. Where they stand so that the motors of one board take nearly all it gives, the protection (Legs::ease) holds both of its legs: the one that shall go stays on the floor and is dragged along
bool Climb::carried(const Pose& body, const std::array<Point, 4>& feet, const std::array<Angles, 4>& joints, std::size_t lifted) const {
  const auto weight = balance(body, feet);
  if (!weight) return false;
  double all = trunk_;
  auto at = feet;
  std::array<double, 4> give{1.0, 1.0, 1.0, 1.0};
  give[lifted] = 0.0;
  for (std::size_t i = 0; i < 4; ++i) all += legs_[i].weight(joints[i])[0], at[i][0] -= (*weight)[0], at[i][1] -= (*weight)[1];
  const auto shares = Gait::share(at, give);
  std::array<double, 2> takes{kIdleAmperes, kIdleAmperes};  // the left board and the right one
  for (std::size_t i = 0; i < 4; ++i)
    for (const double lift : legs_[i].lift(joints[i])) takes[i % 2] += amperes(all * shares[i] * lift, 0.0);
  return std::max(takes[0], takes[1]) < kTakes[strict_ ? 1 : 0];
}

// Moves the weight to between the feet that carry
double Climb::inside(double& x, double& y, const std::array<Point, 4>& feet, std::optional<std::size_t> lifted) const {
  const double least = strict_ ? inside_ : kInsideThen;
  double moved = 0.0;
  for (std::size_t i = 0; i < 4; ++i) {  // each side of what carries, seen from its middle
    static constexpr std::array<std::size_t, 4> kRound{0, 2, 3, 1};
    const std::size_t a = kRound[i];
    std::size_t b = kRound[(i + 1) % 4];
    if (lifted && a == *lifted) continue;
    if (lifted && b == *lifted) b = kRound[(i + 2) % 4];
    const double ex = feet[b][0] - feet[a][0], ey = feet[b][1] - feet[a][1], length = std::hypot(ex, ey), in = (ex * (y - feet[a][1]) - ey * (x - feet[a][0])) / length;
    if (in < least) x -= ey / length * (least + 0.002 - in), y += ex / length * (least + 0.002 - in), moved += least - in;
  }
  return moved;
}

// Where the weight is against the plate, when the foot leaves the floor and when it comes down: a leg is a sixth of the whole, and when it goes 30 cm the weight goes 2 to 3 cm with it
std::optional<std::array<std::array<double, 2>, 2>> Climb::swung(const Pose& body, const std::array<Point, 4>& feet, const std::vector<Point>& also, std::optional<std::size_t> lifted) const {
  auto there = feet;
  if (lifted && !also.empty()) there[*lifted] = also.back();
  const auto first = balance(body, feet), last = balance(body, there);
  if (!first || !last) return std::nullopt;
  return {{{{(*first)[0] - body.x, (*first)[1] - body.y}, {(*last)[0] - body.x, (*last)[1] - body.y}}}};
}

// Moves the body until this weight is inside. m, by how much
double Climb::hold(Pose& body, const std::array<double, 2>& weight, const std::array<Point, 4>& feet, std::optional<std::size_t> lifted) const {
  double x = body.x + weight[0], y = body.y + weight[1];
  const double moved = inside(x, y, feet, lifted);
  body.x = x - weight[0], body.y = y - weight[1];
  return moved;
}

// Moves the body, as high and as tilted as it is, to where its weight is between the feet that carry and every leg reaches its foot: each of these is a circle or a side of a triangle, and it goes from one to the other until
// all of them hold. False: there is no such place. Much quicker than to try many
bool Climb::settle(Pose& body, const std::array<Point, 4>& feet, const std::vector<Point>& also, std::optional<std::size_t> lifted) const {
  const double c = std::cos(body.yaw), s = std::sin(body.yaw);
  // every foot as the plate sees it from here. The plate does not turn here: when it moves, they all move alike
  const auto ex = seen({0.0, 0.0, 0.0, body.roll, body.pitch, body.yaw}, {1.0, 0.0, 0.0}), ey = seen({0.0, 0.0, 0.0, body.roll, body.pitch, body.yaw}, {0.0, 1.0, 0.0});
  const double x0 = body.x, y0 = body.y;
  std::vector<std::pair<std::size_t, Point>> all;
  for (std::size_t i = 0; i < 4; ++i) all.push_back({i, seen(body, feet[i])});
  if (lifted)
    for (const auto& point : also) all.push_back({*lifted, seen(body, point)});
  std::array<std::array<double, 2>, 2> weights{};
  for (int round = 0; round < 2; ++round) {
    bool holds = false;
    for (int turn = 0; turn < 60 && !holds; ++turn) {
      double moved = 0.0;
      for (const auto& weight : weights) moved += hold(body, weight, feet, lifted);
      for (const auto& [leg, foot] : all) {
        const double dx = body.x - x0, dy = body.y - y0;
        const auto [out, left, far] = legs_[leg].beyond({foot[0] - ex[0] * dx - ey[0] * dy, foot[1] - ex[1] * dx - ey[1] * dy, foot[2] - ex[2] * dx - ey[2] * dy});
        if (far <= 0.0) continue;
        const double more = 1.0 + 0.003 / far;  // a little too far each time: it comes to an end sooner
        body.x += more * (c * out - s * left), body.y += more * (s * out + c * left), moved += far;
      }
      holds = moved < 0.002;
    }
    if (!holds) return false;
    const auto found = swung(body, feet, also, lifted);
    if (!found) return false;
    weights = *found;
  }
  return true;
}

// The lower plate, and the camera before it
bool Climb::above(const Pose& body, const Floor& floor) const {
  const auto turned = srf_engine::math::from_rpy(body.roll, body.pitch, body.yaw);
  for (double x = -0.13; x < 0.18; x += 0.03)
    for (double y = -0.12; y < 0.13; y += 0.04) {
      const auto at = srf_engine::math::rotate(turned, srf_engine::msgs::Vector3{x, y, kBelly});
      if (const auto under = floor(body.x + at.x, body.y + at.y); under && body.z + at.z < *under + kClear) return false;
    }
  return true;
}

// The same height and tilt, moved until the weight is inside the feet that carry. Empty: a leg does not reach, or the body comes too near to the floor
std::optional<Pose> Climb::fit(Pose body, const std::array<Point, 4>& feet, const std::vector<Point>& also, std::optional<std::size_t> lifted, const Floor& floor) const {
  for (int round = 0; round < 3; ++round) {
    const auto weights = swung(body, feet, also, lifted);
    if (!weights) return std::nullopt;
    double moved = 0.0;
    for (int turn = 0; turn < 6; ++turn) {
      moved = 0.0;
      for (const auto& weight : *weights) moved += hold(body, weight, feet, lifted);
    }
    if (moved > 0.004) return std::nullopt;  // no place holds both
  }
  if (lifted)
    for (const auto& point : also)
      if (!legs_[*lifted].solve(seen(body, point))) return std::nullopt;
  if (lifted)
    for (const auto& point : also)
      if (!free(*lifted, body, point, floor)) return std::nullopt;
  for (std::size_t i = 0; i < 4; ++i)
    if (!free(i, body, feet[i], floor)) return std::nullopt;
  if (!above(body, floor)) return std::nullopt;
  std::array<Angles, 4> joints{};
  for (std::size_t i = 0; i < 4; ++i) joints[i] = *legs_[i].solve(seen(body, feet[i]));
  if (lifted && !carried(body, feet, joints, *lifted)) return std::nullopt;
  if (!apart_) return body;
  if (!apart_(joints, strict_)) return std::nullopt;
  if (lifted)
    for (const auto& point : also) {
      joints[*lifted] = *legs_[*lifted].solve(seen(body, point));
      if (!apart_(joints, strict_)) return std::nullopt;
    }
  return body;
}

Point Climb::home(std::size_t leg, const Place& at, Stand stand) const {
  auto one = legs_[leg].at(kRadius, 0.0);
  auto &beside = one[stand.across], &along = one[1 - stand.across];
  if (stand.stance == Stance::Slim) beside = std::copysign(kSlim, beside);
  if (stand.stance == Stance::Staggered) {
    along -= std::copysign(beside > 0.0 ? kStagger : -kStagger, along);
    beside = beside > 0.0 ? kNearFoot : -kFarFoot;
  }
  const double c = std::cos(at.yaw), s = std::sin(at.yaw);
  return {at.x + c * one[0] - s * one[1], at.y + s * one[0] + c * one[1], 0.0};
}

// The flat place that is nearest to where the foot belongs when the chameleon is at `at`
std::optional<Point> Climb::spot(std::size_t leg, const Place& at, Stand stand, const Floor& floor) const {
  const double c = std::cos(at.yaw), s = std::sin(at.yaw);
  const auto here = home(leg, at, stand);
  for (const auto& [along, beside] : {Two{0, 0}, Two{1, 0}, Two{-1, 0}, Two{0, 1}, Two{0, -1}, Two{2, 0}, Two{-2, 0}, Two{1, 1}, Two{1, -1}, Two{-1, 1}, Two{-1, -1}, Two{0, 2}, Two{0, -2}, Two{3, 0}, Two{-3, 0}}) {
    const double x = here[0] + kAside * (c * along - s * beside), y = here[1] + kAside * (s * along + c * beside);
    if (std::any_of(nothing_.begin(), nothing_.end(), [&](const Point& one) { return std::hypot(one[0] - x, one[1] - y) < kEdge; })) continue;
    if (const auto height = flat(x, y, floor)) return Point{x, y, *height};
  }
  return std::nullopt;
}

// How the foot gets there, and how the body leans for it
std::optional<Climb::Plan> Climb::plan(std::size_t leg, const Point& to, const std::array<Point, 4>& feet, const Place& then, const Floor& floor) const {
  const auto& from = feet[leg];
  const double dx = to[0] - from[0], dy = to[1] - from[1], way = std::max(1e-6, std::hypot(dx, dy));
  double top = std::max(from[2], to[2]);
  for (int i = 0; i <= 20; ++i)
    for (const double beside : {-0.03, 0.0, 0.03})
      if (const auto at = floor(from[0] + dx * i / 20.0 - dy / way * beside, from[1] + dy * i / 20.0 + dx / way * beside)) top = std::max(top, *at);
  top += kLift;
  const auto lean = posture(feet, {{from[0], from[1], top}, {(from[0] + to[0]) / 2.0, (from[1] + to[1]) / 2.0, top}, {to[0], to[1], top}, to}, leg, then, floor);
  return lean ? std::optional<Plan>{{to, top, *lean}} : std::nullopt;
}

Pose Climb::between(const Pose& from, const Pose& to, double t) { return {mix(from.x, to.x, t), mix(from.y, to.y, t), mix(from.z, to.z, t), mix(from.roll, to.roll, t), mix(from.pitch, to.pitch, t), mix(from.yaw, to.yaw, t)}; }

// The body goes straight to there. When it or its legs would touch something on the way: first up or level where it is, then across, then down. The next one last. Empty: there is no way
std::vector<Pose> Climb::route(const Pose& to, const Floor& floor) const {
  const auto joints = [&](const Pose& body) -> std::optional<std::array<Angles, 4>> {
    std::array<Angles, 4> out{};
    for (std::size_t leg = 0; leg < 4; ++leg) {
      const auto one = legs_[leg].solve(seen(body, feet_[leg]));
      if (!one) return std::nullopt;
      out[leg] = *one;
    }
    return out;
  };
  const auto begins = joints(pose_);
  const bool touches = apart_ && begins && !apart_(*begins, false), low = !above(pose_, floor);  // it stands so already: then out of it, however that goes
  const auto free = [&](const Pose& from, const Pose& next) {
    for (const int i : {5, 2, 8, 1, 9, 3, 7, 4, 6}) {
      const auto body = between(from, next, i / 10.0);
      if (!low && !above(body, floor)) return false;
      const auto now = joints(body);
      if (!now || (apart_ && !touches && !apart_(*now, false))) return false;
    }
    return true;
  };
  if (free(pose_, to)) return {to};
  for (const double up : {0.0, 0.02, -0.02, 0.04, -0.04, 0.06, -0.06, -0.08})
    for (const double pitch : {0.0, pose_.pitch, to.pitch, 0.15, -0.15, -0.3}) {
      const double z = std::max(pose_.z, to.z) + up;
      const Pose a{pose_.x, pose_.y, z, 0.0, pitch, pose_.yaw}, b{to.x, to.y, z, 0.0, pitch, to.yaw}, half = between(a, b, 0.5);
      if (free(half, to)) {
        if (free(pose_, half)) return {to, half};
        if (free(a, half) && free(pose_, a)) return {to, half, a};
      }
      if (free(b, to) && free(pose_, a) && free(a, b)) return {to, b, a};
    }
  return {};
}

void Climb::lean(const Pose& to, const Floor& floor) {
  then_ = route(to, floor);
  if (then_.empty()) then_ = {to};
  const auto first = then_.back();
  then_.pop_back(), go_to(first);
}

void Climb::go_to(const Pose& to) {
  phase_ = Phase::Lean, from_ = pose_, to_ = to, time_ = 0.0;
  lasts_ = std::max({kQuickest, 1.5 * std::hypot(to_.x - from_.x, to_.y - from_.y) / kShift, 1.5 * std::abs(to_.z - from_.z) / kUp, 1.5 * std::max({std::abs(to_.roll - from_.roll), std::abs(to_.pitch - from_.pitch), std::abs(to_.yaw - from_.yaw)}) / kTilt});
}

// The shortest way for the next kFar, in its head. The feet go in pairs, across the way: both front feet to their next place, both hind feet to theirs. So no foot is left alone under a step, where no posture of the
// body could lift it any more (Ye et al. 2021, "Optimized Static Gait for Quadruped Robots Walking on Stairs"). All that is left to choose is how far each pair goes, and when: a search over two numbers (A*)
// How much it has to turn to stand square before the next edge: a pair of feet goes over it together. 0: there is none, or it comes at a slant on purpose
double Climb::skew(const Floor& floor) const {
  const double c = std::cos(middle_.yaw), s = std::sin(middle_.yaw);
  std::array<double, 2> edge{};
  for (const std::size_t i : {0u, 1u}) {
    const double y = i == 0 ? kBeside : -kBeside;
    std::optional<double> before;
    bool found = false;
    for (double x = -0.25; x < 0.8 && !found; x += 0.01) {
      const auto here = floor(middle_.x + c * x - s * y, middle_.y + s * x + c * y);
      if (here && before && std::abs(*here - *before) > kRough) edge[i] = x, found = true;
      if (here) before = here;
    }
    if (!found) return 0.0;
  }
  const double turn = -std::atan2(edge[0] - edge[1], 2.0 * kBeside);
  return std::abs(turn) < kSquare ? turn : 0.0;
}

void Climb::think(const Velocity& wanted, const Floor& floor) {
  auto& now = thoughts_.emplace();
  now.wanted = wanted;
  if (strict_ && wanted.x > 0.0 && across(wanted) == 1) middle_.yaw += skew(floor);
  if (across(wanted) == 0) now.pairs = {{{0, 2}, {1, 3}}};
  now.nodes = {{feet_, {}, {}, 0.0, 0, {}}};
  for (std::size_t pair = 0; pair < 2; ++pair)
    for (const auto leg : now.pairs[pair]) {
      double nearest = 1e9, at = 0.0;
      auto as = Stance::Even;
      for (const auto stance : {Stance::Even, Stance::Slim, Stance::Staggered})
        for (double way = -0.3; way < 0.3; way += kGrid) {
          const auto place = home(leg, ahead(way, wanted), {stance, across(wanted)});
          if (const double far = std::hypot(place[0] - feet_[leg][0], place[1] - feet_[leg][1]) + (stance == Stance::Even ? 0.0 : kAside); far < nearest) nearest = far, at = way, as = stance;
        }
      now.nodes[0].way[pair] += at / 2.0;
      now.open.push({0.0, 0, pair, static_cast<int>(std::lround(at / kGrid)), as});  // one foot of a pair may have gone without the other: beside it
    }
  grow(0, floor);
}

// From here on, for each pair: as far as it gets, close before what is in the way, close behind it, and where it carries best while the other pair reaches over something. Every place would be 20 times the thinking
void Climb::grow(std::size_t from, const Floor& floor) {
  const auto& wanted = thoughts_->wanted;
  const std::size_t along = 1 - across(wanted);
  const double apart = std::abs(legs_[thoughts_->pairs[0][0]].at(kRadius, 0.0)[along]) + std::abs(legs_[thoughts_->pairs[1][0]].at(kRadius, 0.0)[along]);  // on a flat floor
  bool dark = false;  // it would go on there, but nobody has seen the floor
  for (std::size_t pair = 0; pair < 2; ++pair)
    for (const auto stance : {Stance::Even, Stance::Slim, Stance::Staggered}) {
      const auto node = thoughts_->nodes[from];
      const auto stands = [&](int to) {
        const auto at = ahead(to * kGrid, wanted);
        return to * kGrid < kFar + kStride && std::abs(to * kGrid - node.way[pair]) < kStride + kGrid / 2.0 && std::abs(to * kGrid - node.way[1 - pair]) < kApart + kGrid / 2.0 && std::ranges::all_of(thoughts_->pairs[pair], [&](std::size_t leg) {
          const auto foot = home(leg, at, Stand{stance, across(wanted)});
          return std::ranges::none_of(thoughts_->pairs[1 - pair], [&](std::size_t other) { return std::hypot(foot[0] - node.feet[other][0], foot[1] - node.feet[other][1]) < kHands; }) &&
                 std::ranges::any_of(std::array{0.0, kAside, -kAside}, [&](double more) {  // one foot a little before the other: nobody comes quite straight to a step
                   const double c = std::cos(at.yaw), s = std::sin(at.yaw);
                   return (across(wanted) == 1 ? flat(foot[0] + c * more, foot[1] + s * more, floor) : flat(foot[0] - s * more, foot[1] + c * more, floor)).has_value();
                 });
        });
      };
      const int least = static_cast<int>(std::lround(std::max(-kBehind, node.way[pair] - kStride) / kGrid)), most = static_cast<int>(std::lround((node.way[pair] + kStride) / kGrid));
      for (int to = least, begins = least; to <= most; ++to) {
        unseen_ = false;
        if (!stands(to)) { begins = to + 1, dark = dark || (unseen_ && to * kGrid > node.way[pair]); continue; }
        const double between = apart + (pair == 1 ? 1.0 : -1.0) * (to * kGrid - node.way[1 - pair]);  // the two pairs
        if ((to - begins) % kEvery != 0 && stands(to + 1) && std::ranges::none_of(kCarries, [&](double one) { return std::abs(between - one) < kGrid / 2.0; })) continue;
        const double way = to * kGrid, left = 2.0 * (std::max(0.0, kFar - way) + std::max(0.0, kFar - node.way[1 - pair])) / kStride;  // feet
        thoughts_->open.push({node.cost + (stance == Stance::Even ? 2.0 : 3.0) + kEager * left, from, pair, to, stance});
      }
    }
  auto& edge = thoughts_->edge;
  const auto far = [&](std::size_t node) { return thoughts_->nodes[node].way[0] + thoughts_->nodes[node].way[1]; };
  if (dark && (!edge || far(from) > far(*edge))) edge = from;
}

// A few of them in every cycle: it stands on four feet meanwhile. True: it is through
bool Climb::search(const Floor& floor) {
  auto& [wanted, pairs, nodes, open, been, edge, tries, found] = *thoughts_;
  for (int more = kThinks; more > 0;) {
    if (open.empty() || tries == kTries) {
      unseen_ = edge.has_value();
      if (edge) found = steps(*edge);
      return true;
    }
    const auto next = open.top();
    open.pop();
    auto way = nodes[next.from].way;
    way[next.pair] = next.to * kGrid;
    auto stance = nodes[next.from].stance;
    stance[next.pair] = next.stance;
    const std::array<int, 4> here{static_cast<int>(std::lround(way[0] / kAlike)), static_cast<int>(std::lround(way[1] / kAlike)), static_cast<int>(stance[0]), static_cast<int>(stance[1])};
    if (been.contains(here)) continue;
    const auto& legs = pairs[next.pair];
    std::array<std::optional<Point>, 2> to;
    unseen_ = false;
    for (std::size_t i = 0; i < 2; ++i) to[i] = spot(legs[i], ahead(way[next.pair], wanted), Stand{next.stance, across(wanted)}, floor);
    if (!to[0] || !to[1]) {
      const auto& from = nodes[next.from].way;
      if (unseen_ && way[next.pair] > from[next.pair] && (!edge || from[0] + from[1] > nodes[*edge].way[0] + nodes[*edge].way[1])) edge = next.from;
      continue;
    }
    ++tries, --more;
    const auto then = ahead((way[0] + way[1]) / 2.0, wanted);
    for (const std::size_t one : {0u, 1u}) {  // either of them first
      Node node = nodes[next.from];
      node.from = next.from, node.steps.clear();
      bool goes = true;
      for (const std::size_t i : {one, 1 - one}) {
        auto& foot = node.feet[legs[i]];
        if (std::hypot((*to[i])[0] - foot[0], (*to[i])[1] - foot[1]) < kHome) continue;
        const auto step = plan(legs[i], *to[i], node.feet, then, floor);
        if (!(goes = step.has_value())) break;
        node.steps.push_back({legs[i], ahead(way[next.pair], wanted), Stand{next.stance, across(wanted)}, then});
        foot = *to[i], node.cost += 1.0;
      }
      if (!goes) continue;
      been.insert(here), node.way = way, node.stance = stance, node.cost += next.stance == Stance::Even ? 0.0 : 1.0, nodes.push_back(node);
      if (way[0] > kFar - kGrid / 2.0 && way[1] > kFar - kGrid / 2.0) return found = steps(nodes.size() - 1), true;
      grow(nodes.size() - 1, floor);
      break;
    }
  }
  return false;
}

std::vector<Climb::Step> Climb::steps(std::size_t to) const {
  std::vector<Step> out;
  for (; to != 0; to = thoughts_->nodes[to].from) out.insert(out.end(), thoughts_->nodes[to].steps.rbegin(), thoughts_->nodes[to].steps.rend());
  return out;
}

void Climb::decide(const Velocity& wanted, const Floor& floor) {
  phase_ = Phase::Stand;
  if (finishing()) {
    middle_.x = middle_.y = 0.0;
    double height = 0.0;
    for (const auto& foot : feet_) middle_.x += foot[0] / 4.0, middle_.y += foot[1] / 4.0, height += foot[2] / 4.0;
    for (std::size_t i = 0; i < 4; ++i) {
      const std::size_t leg = kForward[leg_];
      const auto place = home(leg, middle_);
      leg_ = leg;
      if (std::hypot(place[0] - feet_[leg][0], place[1] - feet_[leg][1]) < kHome) continue;
      const auto to = spot(leg, middle_, {Stance::Even, 1}, floor);
      if (const auto found = to ? plan(leg, *to, feet_, middle_, floor) : std::nullopt) return plan_ = *found, lean(plan_.lean, floor);
    }
    leg_ = 4;  // no foot goes: only the body
    return lean({middle_.x, middle_.y, height + finishes_, 0.0, 0.0, middle_.yaw}, floor);
  }
  if (wanted.x == 0.0 && wanted.y == 0.0 && wanted.yaw == 0.0) return stuck_.clear(), looked_ = 0, tidies_ = tidied_ = false, void();
  if (begins_ && !finishing()) return begins_ = false, void(look(floor));
  const double speed = std::hypot(wanted.x, wanted.y, wanted.yaw), went = std::hypot(going_.x, going_.y, going_.yaw);
  if (!way_.empty() && (wanted.x * going_.x + wanted.y * going_.y + wanted.yaw * going_.yaw) < 0.95 * speed * went) way_.clear();  // somewhere else now
  while (!way_.empty()) {
    const auto step = step_ = way_.back();
    way_.pop_back();
    const auto to = spot(step.leg, step.at, step.stand, floor);
    if (to && std::hypot((*to)[0] - feet_[step.leg][0], (*to)[1] - feet_[step.leg][1]) < kHome) continue;
    const auto found = to ? firm(step.leg, *to, step.then, floor) : std::nullopt;
    if (found) return stuck_.clear(), looked_ = 0, plan_ = *found, leg_ = step.leg, middle_ = step.then, lean(plan_.lean, floor);
    way_.clear();  // the floor or the feet are not as it thought
  }
  if (tidies_ && !tidy(floor)) tidies_ = false;
  if (!tidies_) think(wanted, floor);
}

// The step it really takes, with the weight as far inside as it goes: the search asks only whether there is one. Last with what the search keeps for errors: the feet are a little beside what it thought of
std::optional<Climb::Plan> Climb::firm(std::size_t leg, const Point& to, const Place& then, const Floor& floor) {
  std::optional<Plan> found;
  for (const double inside : kFirm)
    if (inside_ = inside; !found) found = plan(leg, to, feet_, then, floor), found = found && !route(found->lean, floor).empty() ? found : std::nullopt;
  inside_ = kInside;
  if (!found) strict_ = false, found = plan(leg, to, feet_, then, floor), strict_ = true, found = found && !route(found->lean, floor).empty() ? found : std::nullopt;
  return found;
}

// One foot nearer to how it stands on a flat floor, here or a little further back. After a slip the feet stand as no pair of steps begins, and from there the search finds no way
bool Climb::tidy(const Floor& floor) {
  Place at{0.0, 0.0, middle_.yaw};
  for (const auto& foot : feet_) at.x += foot[0] / 4.0, at.y += foot[1] / 4.0;
  for (const double back : {0.0, 0.04, 0.08, 0.12, 0.16, -0.04}) {
    const Place place{at.x - std::cos(at.yaw) * back, at.y - std::sin(at.yaw) * back, at.yaw};
    std::array<std::optional<Point>, 4> to;
    for (std::size_t leg = 0; leg < 4; ++leg) to[leg] = spot(leg, place, {Stance::Even, 1}, floor);
    if (!std::ranges::all_of(to, [](const auto& one) { return one.has_value(); })) continue;
    std::array<std::size_t, 4> order{0, 1, 2, 3};
    const auto far = [&](std::size_t leg) { return std::hypot((*to[leg])[0] - feet_[leg][0], (*to[leg])[1] - feet_[leg][1]); };
    std::ranges::sort(order, std::greater{}, far);
    for (const auto leg : order)
      if (far(leg) > kTidy)
        if (const auto found = firm(leg, *to[leg], place, floor)) return plan_ = *found, leg_ = leg, middle_ = place, lean(plan_.lean, floor), true;
  }
  return false;
}

void Climb::go(const Floor& floor) {
  const auto wanted = thoughts_->wanted;
  const auto found = std::move(thoughts_->found);
  thoughts_.reset();
  const bool strict = std::exchange(strict_, true);
  if (found && !found->empty()) return tidied_ = false, way_ = *found, going_ = wanted, decide(wanted, floor);
  if (strict && !(unseen_ && wanted.x > 0.0 && looked_ < 2)) return strict_ = false, think(wanted, floor);
  const bool dark = unseen_;
  if (dark && wanted.x > 0.0 && look(floor)) return;
  if (!tidied_ && tidy(floor)) return looked_ = 0, stuck_.clear(), tidies_ = tidied_ = true, void();
  stuck_ = dark ? "unseen" : "foothold";
  std::fputs("\n", stderr);
}

bool Climb::look(const Floor& floor) {
  if (looked_ < 2) {
    double height = 0.0;
    for (const auto& foot : feet_) height += foot[2] / 4.0;
    for (const double pitch : {kDown[static_cast<std::size_t>(looked_)], 0.1, 0.0})
      for (const double up : {0.19, 0.17, 0.15, 0.13}) {
        const auto pose = fit({middle_.x, middle_.y, height + up, 0.0, pitch, middle_.yaw}, feet_, {}, std::nullopt, floor);
        if (!pose) continue;
        stuck_.clear(), ++looked_, lean(*pose, floor), phase_ = Phase::Look;
        return true;
      }
  }
  return false;
}

// A foot comes down where the legs bend to under the weight, some centimetres beside where it was told to: the next step begins from there
void Climb::take_feet() {
  for (std::size_t i = 0; i < 4; ++i) feet_[i][0] = felt_[i][0], feet_[i][1] = felt_[i][1];
  pose_.z = really_.z, pose_.roll = really_.roll, pose_.pitch = really_.pitch;  // all of it, so that the joints are told to be where they are: else the body jumps
}

// m: how far a foot that carries is from where it shall be
double Climb::off() const {
  double most = 0.0;
  for (std::size_t i = 0; i < 4; ++i)
    if (!(i == leg_ && (phase_ == Phase::Swing || phase_ == Phase::Touch))) most = std::max(most, std::hypot(felt_[i][0] - feet_[i][0], felt_[i][1] - feet_[i][1]));
  return most;
}

// up, across, down, and the last bit slowly
Point Climb::swings(double t) const {
  const double up = plan_.top - start_[2], across = std::hypot(plan_.to[0] - start_[0], plan_.to[1] - start_[1]), down = plan_.top - down_, way = t * (up + across + down);
  const double part = across > 0.0 ? std::clamp((way - up) / across, 0.0, 1.0) : 1.0;
  return {mix(start_[0], plan_.to[0], part), mix(start_[1], plan_.to[1], part), way < up ? start_[2] + way : way < up + across ? plan_.top : plan_.top - (way - up - across)};
}

void Climb::swing() {
  phase_ = Phase::Swing, time_ = waits_ = 0.0, down_ = plan_.to[2] + kOver;
  lasts_ = std::max(kQuickest, 1.5 * (2.0 * plan_.top - start_[2] - down_ + std::hypot(plan_.to[0] - start_[0], plan_.to[1] - start_[1])) / kFoot);
  auto before = legs_[leg_].solve(seen(pose_, start_));
  for (int i = 1; i <= 20; ++i) {  // where the leg is folded, 3 cm up are 0.7 rad of one joint
    const auto now = legs_[leg_].solve(seen(pose_, swings(i / 20.0)));
    for (std::size_t k = 0; now && before && k < 4; ++k) lasts_ = std::max(lasts_, std::abs((*now)[k] - (*before)[k]) * 20.0 * 1.5 / kTurn);
    if (now) before = now;
  }
}

// The feet on the floor stand where they stand. When it goes on telling them to be some centimetres beside that, the legs push against each other, more and more, until the motors take all the board gives. So they are told to be
// where they are against each other. What is left is how far the body as a whole is behind, and that is for the joints to make good
void Climb::give_way(double dt) {
  std::vector<std::size_t> carry;
  for (std::size_t i = 0; i < 4; ++i)
    if (!(i == leg_ && (phase_ == Phase::Swing || phase_ == Phase::Touch))) carry.push_back(i);
  const double n = static_cast<double>(carry.size());
  double x = 0.0, y = 0.0, dx = 0.0, dy = 0.0, turns = 0.0, far = 0.0;
  for (const auto i : carry) x += feet_[i][0] / n, y += feet_[i][1] / n, dx += (felt_[i][0] - feet_[i][0]) / n, dy += (felt_[i][1] - feet_[i][1]) / n;
  for (const auto i : carry) {
    const double rx = feet_[i][0] - x, ry = feet_[i][1] - y;
    turns += rx * (felt_[i][1] - feet_[i][1] - dy) - ry * (felt_[i][0] - feet_[i][0] - dx), far += rx * rx + ry * ry;
  }
  turns /= far;
  for (const auto i : carry) {
    const double rx = feet_[i][0] - x, ry = feet_[i][1] - y, part = std::min(1.0, dt / kGives);
    feet_[i][0] += part * (felt_[i][0] - feet_[i][0] - dx + turns * ry), feet_[i][1] += part * (felt_[i][1] - feet_[i][1] - dy - turns * rx);
  }
}

void Climb::advance(double dt, const Velocity& wanted, const Floor& floor) {
  if (done_) return;
  give_way(dt);
  if (phase_ == Phase::Stand && thoughts_) {
    if (finishing() || (wanted.x == 0.0 && wanted.y == 0.0 && wanted.yaw == 0.0)) thoughts_.reset(), strict_ = true;
    else if (search(floor)) go(floor);
    return;
  }
  if (phase_ == Phase::Stand) {
    if (!stuck_.empty() && (time_ += dt) < kAgain) return;  // to look for a place takes a while
    time_ = 0.0, decide(wanted, floor);
  }
  if (phase_ == Phase::Stand) return;
  if (off() > kSlipped) {  // what it was about to do is not for where it stands now: the foot down where it is, and think anew
    way_.clear(), returns_ = false;
    const bool up = phase_ == Phase::Swing || phase_ == Phase::Touch;
    take_feet();
    if (!up) return leant_ = 0.0, gave_.fill(1.0), phase_ = Phase::Stand, void();
    const auto& foot = feet_[leg_];
    plan_.to = {foot[0], foot[1], floor(foot[0], foot[1]).value_or(0.0)}, phase_ = Phase::Touch, lowest_ = felt_[leg_][2], still_ = 0.0;
  }
  time_ += dt;
  const double t = smooth(std::min(1.0, time_ / lasts_));
  if (phase_ == Phase::Lean || phase_ == Phase::Look) {
    pose_ = between(from_, to_, t);
    if (!then_.empty()) {
      if (time_ < lasts_) return;
      const auto phase = phase_;
      const auto next = then_.back();
      return then_.pop_back(), go_to(next), phase_ = phase, void();
    }
    if (phase_ == Phase::Look) {
      if (time_ >= lasts_ + kLook) phase_ = Phase::Stand, take_feet();
      return;
    }
    leant_ = t;
    if (time_ < lasts_ || (off() > kThere && time_ < lasts_ + kWaits)) return;  // the weight is where it shall be when the body is there, not when the time is over
    if (leg_ == 4) return phase_ = Phase::Stand, done_ = true, void();
    strict_ = false;
    const bool good = fit(pose_, feet_, {{feet_[leg_][0], feet_[leg_][1], plan_.top}, plan_.to}, leg_, floor).has_value();
    strict_ = true;
    if (!good && again_++ < 3) return way_.push_back(step_), decide(wanted, floor);  // the feet have moved meanwhile
    again_ = 0;
    start_ = feet_[leg_];
    swing();
    return;
  }
  auto& foot = feet_[leg_];
  const double felt = felt_[leg_][2] - foot[2];  // against where it was told to be
  if (phase_ == Phase::Touch) {
    foot[2] -= kFeels * dt;
    if (felt_[leg_][2] < lowest_ - kFalls) lowest_ = felt_[leg_][2], still_ = 0.0;
    still_ += dt;
    const bool caught = still_ > kStill && felt > kHeld && felt_[leg_][2] > plan_.to[2] + kCaught && !returns_;  // on something that was not seen, or against its side: the weight there would turn the body
    if (!caught && still_ > kStill && felt > kHeld) return land(std::abs(felt_[leg_][2] - plan_.to[2]) < kOver ? plan_.to[2] : felt_[leg_][2], wanted, floor);  // what was seen, when it fits: small errors would add up
    if (!caught && foot[2] > plan_.to[2] - kUnder) return;
    if (returns_) return land(foot[2], wanted, floor);
    nothing_.push_back(plan_.to), returns_ = true, way_.clear(), plan_.to = start_, start_ = foot;
    swing();
    return;
  }
  if (std::hypot(felt_[leg_][0] - foot[0], felt_[leg_][1] - foot[1], felt) > kBehindIt && (waits_ += dt) < kWaits) return time_ -= dt, void();  // it hangs on the floor or its joints are slow: across before it is up would drag the others along
  foot = swings(t);
  if (time_ >= lasts_) phase_ = Phase::Touch, lowest_ = felt_[leg_][2], still_ = 0.0;
}

void Climb::land(double height, const Velocity& wanted, const Floor& floor) {
  feet_[leg_][2] = height;
  take_feet();
  gave_.fill(1.0), gave_[leg_] = 0.0, leant_ = 0.0;
  returns_ = false;
  decide(wanted, floor);
}

std::array<double, 4> Climb::loads() const {
  std::array<double, 4> give{1.0, 1.0, 1.0, 1.0};
  for (std::size_t i = 0; i < 4 && phase_ != Phase::Stand && phase_ != Phase::Look; ++i) give[i] = gave_[i] + ((i == leg_ ? 0.0 : 1.0) - gave_[i]) * leant_;
  const auto weight = balance(pose_, feet_);
  auto at = feet_;
  for (auto& foot : at) foot[0] -= weight ? (*weight)[0] : pose_.x, foot[1] -= weight ? (*weight)[1] : pose_.y;
  return Gait::share(at, give);
}

}  // namespace chameleon
