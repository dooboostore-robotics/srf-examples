#include "engine/picking/pick_planner.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <random>
#include <stdexcept>
#include <utility>

#include "srf_engine/math.hpp"

namespace openarm_recycling {

namespace math = srf_engine::math;
using srf_engine::msgs::Transform;
using srf_engine::msgs::Vector3;
using srf_manipulation::Joints;
using srf_manipulation::PlanningScene;
using srf_manipulation::Pose;

namespace {
// 들면서 할 수 있는 것: 곧게 드는 길은 관절의 끝에 자주 걸린다. 손을 기울이지는 않는다 (쥔 것이 미끄러진다)
struct Rise {
  double turn = 0.0, pull = 0.0;  // 세운 축으로 도는 각 (rad), 로봇 쪽으로 당기는 거리 (m)
};
constexpr std::array<Rise, 9> kRises{{{0.0, 0.00}, {0.5, 0.00}, {-0.5, 0.00}, {1.0, 0.00}, {-1.0, 0.00}, {0.0, 0.08}, {0.5, 0.08}, {-0.5, 0.08}, {0.0, -0.08}}};

constexpr double kStep = 0.05;       // s: 길의 점 사이
constexpr double kAbove = 0.04;      // m: 손끝이 물건에서 이만큼 떨어진 데서 따라가다 다가간다
constexpr double kBeyond = 0.02;     // m: 기운 손의 손끝은 서 있는 물건의 축을 지나서 닫는다 (× 기운 만큼)
constexpr double kSettle = 0.2;      // s: 내려가기 전에 위에서 함께 가며 흔들림을 재운다
constexpr double kSpare = 0.2;       // s: 다음 길이 늦게 와도 멈추지 않게 더 따라간다
constexpr double kDescend = 0.9;     // s
constexpr double kAhead = 6.0;       // s: 떠나서 만날 때까지의 길이보다 조금 길다
constexpr double kClose = 0.6;       // s: 닫는 동안 벨트와 함께 간다
constexpr double kFollow = 0.9;      // rad/s: 물건을 따라갈 때의 한계. 제어기의 한계는 1.0, 처짐을 고치는 몫이 더 든다
constexpr double kDeep = 0.075;      // m: 물건의 꼭대기가 손끝에서 손바닥 쪽으로 이만큼까지 들어간다 (손바닥은 90 mm)
constexpr double kFingerThick = 0.03, kFingerWide = 0.061, kFingerEnd = 0.009;  // m: 벌린 손가락 하나의 발자국과, 손끝 (hand_tcp) 보다 더 나온 길이 (URDF 의 메시로 잰 값)

double smooth(double s) { return s * s * (3.0 - 2.0 * s); }

Vector3 along(const Vector3& from, const Vector3& velocity, double t) { return {from.x + velocity.x * t, from.y + velocity.y * t, from.z + velocity.z * t}; }

// 만나는 자리보다 height 만큼 위: 손이 보는 쪽을 거슬러 물러난 자리. 기운 손이 곧게 내려오면 손가락이 물건을 쓰러뜨린다
Vector3 above(const Meeting& meeting, const Vector3& at, double height) {
  const auto facing = math::rotate(meeting.turn, {0.0, 0.0, 1.0});  // 아래를 본다: z < 0
  return {at.x - facing.x * height, at.y - facing.y * height, at.z - facing.z * height};
}

// 물건이 d 쪽으로 차지하는 반폭
double half_extent(const BeltItem& item, const Vector3& d) {
  const Vector3 own = math::rotate(math::conjugate(item.center.rotation), d);
  if (item.round) return item.size[0] / 2 * std::hypot(own.x, own.y) + item.size[2] / 2 * std::abs(own.z);
  return item.size[0] / 2 * std::abs(own.x) + item.size[1] / 2 * std::abs(own.y) + item.size[2] / 2 * std::abs(own.z);
}

bool lies(const BeltItem& item) { return std::abs(math::rotate(item.center.rotation, {0.0, 0.0, 1.0}).z) < 0.5; }

// 병의 목만, 물건인 것처럼. 누운 병의 짧은 목은 뚜껑 너머까지 늘린다: 손가락이 몸통을 비켜야 한다
BeltItem neck_of(const BeltItem& item) {
  auto neck = *item.neck;
  constexpr double kRoom = kFingerWide + 0.006;
  if (lies(item) && neck.size[2] < kRoom) neck.at.z += (kRoom - neck.size[2]) / 2, neck.size[2] = kRoom;
  BeltItem out = item;
  out.center = math::compose(item.center, {neck.at, {}}), out.size = neck.size;
  return out;
}

// 목의 아래: 목을 쥐는 손이 비킬 것
BeltItem body_of(const BeltItem& item) {
  const double tall = item.neck->at.z - item.neck->size[2] / 2 + item.size[2] / 2;
  BeltItem out = item;
  out.name += " body", out.size[2] = tall;
  out.center = math::compose(item.center, {{0.0, 0.0, (tall - item.size[2]) / 2}, {}});
  return out;
}

Pose with(Pose pose, const std::vector<std::string>& joints, const Joints& q) {
  for (std::size_t j = 0; j < q.size(); ++j) pose[joints[j]] = q[j];
  return pose;
}

// item 과 그 곁의 것들: 지나가는 손이 건드릴 만한 것
std::vector<BeltItem> beside(const BeltItem& item, const std::vector<BeltItem>& others) {
  std::vector<BeltItem> out{item};
  std::copy_if(others.begin(), others.end(), std::back_inserter(out), [&](const BeltItem& other) { return other.name != item.name && std::abs(other.center.translation.x - item.center.translation.x) < 0.5; });
  return out;
}

}  // namespace

PickPlanner::PickPlanner(const ArmModel& arm, const openarm_srf::ArmCheck& check, const PlanningScene& scene, PlanningScene::Map map, Belt belt, std::vector<Bin> bins, std::array<double, 2> along, const PickStyle& style, const Pose& now)
    : arm_(arm),
      check_(check),
      scene_(scene),
      map_(std::move(map)),
      belt_(belt),
      bins_(std::move(bins)),
      along_(along),
      style_(style),
      wait_(find_wait(now)),
      seeds_(arm, scene, along_, belt.top, wait_),
      drops_() {
  for (const auto& bin : bins_) drops_.push_back(find_drops(bin, now));
}

bool PickPlanner::takes(const std::string& kind) const {
  return std::any_of(bins_.begin(), bins_.end(), [&](const Bin& bin) { return bin.takes(kind); });
}

std::vector<PickPlanner::Grasp> PickPlanner::grasps(const BeltItem& item) const {
  // 물건의 축에서 15° 마다. 좁은 쪽부터: 넓으면 손가락이 물건을 밀고 내려간다
  const Vector3 axis = math::rotate(item.center.rotation, {0.0, 0.0, 1.0}), side = math::rotate(item.center.rotation, {1.0, 0.0, 0.0});
  const double main = std::hypot(axis.x, axis.y) > 0.5 ? std::atan2(axis.y, axis.x) : std::atan2(side.y, side.x);
  std::vector<Grasp> out;
  for (int k = 0; k < 12; ++k) {
    const double closing = main + k * math::kPi / 12;
    for (std::size_t lean = 0; lean < GraspSeeds::kLeans.size(); ++lean) {
      const double width = 2 * half_extent(item, math::rotate(arm_.downward(closing, GraspSeeds::kLeans[lean].tilt, GraspSeeds::kLeans[lean].outward), {0.0, 1.0, 0.0}));  // 기운 손은 비스듬히 닫힌다: 서 있는 캔은 거기서 더 넓다
      if (width <= style_.widest) for (const double turn : {0.0, math::kPi}) out.push_back({closing + turn, width, lean});
    }
  }
  std::stable_sort(out.begin(), out.end(), [](const Grasp& a, const Grasp& b) { return a.width + 0.007 * static_cast<double>(a.lean) < b.width + 0.007 * static_cast<double>(b.lean); });
  return out;
}

std::vector<PickPlanner::Grasp> PickPlanner::aim(BeltItem& item, std::vector<BeltItem>& others) const {
  auto all = grasps(item);
  if (!all.empty() || !item.neck) return all;
  others.push_back(body_of(item)), item = neck_of(item);
  return grasps(item);
}

bool PickPlanner::fingers_clear(const BeltItem& item, double closing, double z, const std::vector<BeltItem>& others) const {
  const Vector3 d{std::cos(closing), std::sin(closing), 0.0}, across{-d.y, d.x, 0.0};
  for (const auto& other : others) {
    if (other.name == item.name || other.center.translation.z + half_extent(other, {0.0, 0.0, 1.0}) < z - 0.02) continue;
    // 같이 흘러가니 서로의 자리는 그대로다
    const auto there = along(other.center.translation, other.velocity, item.time - other.time);
    const double dx = there.x - item.center.translation.x, dy = there.y - item.center.translation.y;
    const double off = std::abs(dx * d.x + dy * d.y), beside = std::abs(dx * across.x + dy * across.y);
    if (beside < half_extent(other, across) + kFingerWide / 2 && off < half_extent(other, d) + 0.044 + kFingerThick) return false;
  }
  return true;
}

bool PickPlanner::passes(const Motion& motion, double start, const std::vector<BeltItem>& items) const {
  // shortcut: 손은 점 몇 개, 물건은 상자나 원통. 팔꿈치 아래가 병을 건드리면 팔 전체로 봐야 한다
  constexpr double kMargin = 0.012;
  static const std::vector<Vector3> kHand = [] {
    std::vector<Vector3> out;
    for (const double x : {-0.03, 0.03}) for (const double y : {-0.06, 0.06}) for (const double z : {0.0, -0.03, -0.06}) out.push_back({x, y, z});           // 벌린 손가락
    for (const double x : {-0.03, 0.0, 0.03}) for (const double y : {-0.09, -0.045, 0.0, 0.045, 0.09}) for (const double z : {-0.1, -0.15}) out.push_back({x, y, z});  // 손바닥
    return out;
  }();
  for (std::size_t k = 0; k < motion.points.size(); ++k) {
    const auto tip = arm_.tip(motion.points[k]);
    for (const auto& item : items) {
      const auto to_item = math::inverse(Transform{along(item.center.translation, item.velocity, start + motion.times[k] - item.time), item.center.rotation});
      for (const auto& point : kHand) {
        const auto p = math::apply(to_item, math::apply(tip, point));
        const bool beside = item.round ? std::hypot(p.x, p.y) > item.size[0] / 2 + kMargin : std::abs(p.x) > item.size[0] / 2 + kMargin || std::abs(p.y) > item.size[1] / 2 + kMargin;
        if (!beside && std::abs(p.z) < item.size[2] / 2 + kMargin) return false;
      }
    }
  }
  return true;
}

bool PickPlanner::clear(const Motion& motion) const {
  return std::all_of(motion.points.begin(), motion.points.end(), [&](const Joints& q) { return scene_.why_invalid(q).empty(); });
}

bool PickPlanner::clear(const Motion& motion, const Held& held) const {
  const auto blocked = [&](const Vector3& p) {
    std::size_t cell = 0;
    const double at[3] = {p.x, p.y, p.z};
    for (int a = 2; a >= 0; --a) {
      const int i = static_cast<int>(std::floor(at[a] / map_.voxel_size)) - map_.low[static_cast<std::size_t>(a)];
      if (i < 0 || i >= map_.size[static_cast<std::size_t>(a)]) return false;
      cell = cell * static_cast<std::size_t>(map_.size[static_cast<std::size_t>(a)]) + static_cast<std::size_t>(i);
    }
    return map_.cells[cell] == PlanningScene::Cell::kOccupied;
  };
  return std::none_of(motion.points.begin(), motion.points.end(), [&](const Joints& q) {
    const auto tip = arm_.tip(q);
    return std::any_of(held.begin(), held.end(), [&](const Vector3& p) { return blocked(math::apply(tip, p)); });
  });
}

std::optional<Motion> PickPlanner::go(const Joints& from, const Joints& to, const Pose& now) const {
  auto motion = Motion::straight(from, to);
  if (!clear(motion) || !check_.path(arm_.joints(), {to}, with(now, arm_.joints(), from)).empty()) return std::nullopt;
  return motion;
}

std::optional<Motion> PickPlanner::descend(const Meeting& meeting, const Vector3& shift, const Joints& over, const Pose& now) const {
  const double lift_time = 1.0 + (meeting.lift - meeting.at.z) * 3.0;
  const int closed = static_cast<int>(std::lround((kDescend + kClose) / kStep)), steps = static_cast<int>(std::lround((kDescend + kClose + lift_time) / kStep));
  const auto front = math::rotate(arm_.downward(0.0, math::kPi / 2), {0.0, 0.0, 1.0});  // 로봇의 앞
  Motion down;
  Joints q = over;
  const auto go_on = [&](Motion& motion, int from, int to, const Rise& rise) {
    for (int k = from; k <= to; ++k) {
      const double t = k * kStep - kDescend, up = std::clamp((t - kClose) / lift_time, 0.0, 1.0);
      auto at = along(meeting.at, meeting.velocity, std::min(t, kClose) + lift_time * (up - up * up / 2));  // 들면서 벨트의 빠르기에서 천천히 선다
      const double away = 1.0 - smooth(std::clamp(2.0 * (t + kDescend) / kDescend, 0.0, 1.0));              // 옛 자리에서 고친 자리로, 반쯤 내려갈 때까지
      at.x += shift.x * away, at.y += shift.y * away;
      if (up > 0.0) at.y += std::clamp(-front.y * rise.pull, meeting.across[0], meeting.across[1]) * smooth(up);
      at = t < 0.0 ? above(meeting, at, meeting.back * (1.0 - smooth(1.0 + t / kDescend))) : Vector3{at.x, at.y, meeting.at.z + (meeting.lift - meeting.at.z) * smooth(up)};
      Joints next;
      if (!arm_.follow({at, math::multiply(math::from_yaw(rise.turn * smooth(up)), meeting.turn)}, q, next)) return false;
      motion.add(k * kStep, next), q = std::move(next);
    }
    return true;
  };
  if (!go_on(down, 0, closed, {})) return std::nullopt;
  const Joints held = q;
  for (const auto& rise : kRises) {
    auto motion = down;
    q = held;
    if (!go_on(motion, closed + 1, steps, rise) || motion.fastest() > kFollow || !clear(motion)) continue;
    if (check_.path(arm_.joints(), {motion.points.begin(), motion.points.end()}, with(now, arm_.joints(), over)).empty()) return motion;
  }
  return std::nullopt;
}

bool PickPlanner::near(const BeltItem& item) const { return item.center.translation.x + item.velocity.x * kAhead > along_[0]; }

std::optional<Pick> PickPlanner::pick(const BeltItem& whole, const std::vector<BeltItem>& all_items, const Joints& from, const Pose& now, double earliest, bool early, bool daring) const {
  auto item = whole;  // 쥐는 데: 물건, 또는 그 목
  auto others = all_items;  // 목을 쥐면 제 몸통도. 서 있는 병의 몸통은 손가락보다 아래에 있다
  auto all = aim(item, others);
  const bool crest = all.empty() && daring && style_.crests;
  if (crest) for (int turn = 0; turn < 12; ++turn) all.push_back({turn * math::kPi / 6, style_.widest, 0});
  const auto& c = item.center.translation;
  const auto& v = item.velocity;  // 둥근 것은 굴러서 벨트보다 느리다
  if (std::abs(v.z) > style_.falling || v.x < 0.02 || std::hypot(v.x, v.y) > style_.fast) return std::nullopt;  // 아직 떨어지거나 튀거나 걸려 있다
  const double tall = half_extent(item, {0.0, 0.0, 1.0}), top = c.z + tall, bottom = c.z - tall;
  Pick pick;
  pick.item = whole;
  auto& meeting = pick.meeting;
  meeting.velocity = {v.x, v.y, 0.0};
  const auto near_by = beside(item, others);
  for (double x = std::max(along_[0], c.x + v.x * (earliest + kSettle + kDescend + 0.3 - item.time)); x <= along_[1]; x += 0.04) {
    const double meet = item.time + (x - c.x) / v.x;
    const double y = c.y + v.y * (meet - item.time);
    for (const auto& grasp : all) {
      const double tilt = GraspSeeds::kLeans[grasp.lean].tilt;
      meeting.turn = arm_.downward(grasp.closing, GraspSeeds::kLeans[grasp.lean].tilt, GraspSeeds::kLeans[grasp.lean].outward);
      const auto facing = math::rotate(meeting.turn, {0.0, 0.0, 1.0});
      const double below = kFingerEnd * -facing.z + kFingerWide / 2 * std::abs(math::rotate(meeting.turn, {1.0, 0.0, 0.0}).z) + 0.044 * std::abs(math::rotate(meeting.turn, {0.0, 1.0, 0.0}).z);  // 기운 손은 손가락의 모서리가 손끝보다 낮다
      // 누운 것은 가운데보다 낮게: 위쪽 반을 쥐면 아래로 미끄러진다. 선 것은 손바닥이 닿기 전까지 깊게: 병은 위로 갈수록 좁다. 기운 손은 손바닥이 물건 옆으로 가서 더 깊다
      const double z = crest ? top + kFingerEnd - 0.002 : std::max({top - kDeep / std::cos(tilt), std::min(bottom + 0.025, c.z - 0.005), bottom + below + 0.003});
      if (!crest && z > c.z + 0.003 && top - z < (daring && style_.thin ? 0.002 - kFingerEnd : kDeep / 2)) continue;
      const Joints* seed = seeds_.near(x, y, z, grasp.closing, grasp.lean);
      if (seed == nullptr || !fingers_clear(item, grasp.closing, z, lies(whole) ? others : all_items)) continue;
      meeting.at = {x + facing.x * kBeyond, y + facing.y * kBeyond, z};
      const double wide = half_extent(whole, {0.0, 1.0, 0.0}) + 0.01, at = y + whole.center.translation.y - c.y;
      meeting.across = {std::min(0.0, wide - belt_.half - at), std::max(0.0, belt_.half - wide - at)};
      meeting.lift = std::max(z + 0.12, belt_.rail + z - (whole.center.translation.z - half_extent(whole, {0.0, 0.0, 1.0})) + 0.04);
      meeting.back = top - z + kAbove, meeting.closing = grasp.closing;
      if (tilt > 0.0) meeting.back = std::min(meeting.back, (half_extent(item, {facing.x / std::sin(tilt), facing.y / std::sin(tilt), 0.0}) + kAbove) / std::sin(tilt));  // 옆으로 빠지는 것이 더 가깝다
      const auto waiting = [&](double t) { return Transform{above(meeting, along(meeting.at, meeting.velocity, t), meeting.back), meeting.turn}; };
      Joints reach, over, q;
      if (!arm_.follow({meeting.at, meeting.turn}, *seed, reach) || !arm_.follow(waiting(-kDescend), reach, q) || !arm_.follow(waiting(-kDescend - kSettle), q, over)) continue;
      for (const double up : {0.0, 0.08, 0.16}) {  // 곧장 가는 길이 물건을 치면 더 높이 갔다가 내려온다
        std::optional<Motion> approach = Motion::straight(from, over);
        if (up > 0.0) {
          Joints high;
          auto raised = waiting(-kDescend - kSettle);
          raised.translation.z += up;
          if (!arm_.follow(raised, over, high)) continue;
          approach = Motion::straight(from, high);
          const auto down = Motion::straight(high, over, approach->end());
          for (std::size_t k = 1; k < down.points.size(); ++k) approach->add(down.times[k], down.points[k]);
        }
        const double arrived = approach->end();
        if (earliest + arrived + kSettle + kDescend > meet) continue;
        double stands = early ? meet - kDescend - kSettle - arrived - earliest : 0.0;  // 위에 가서 물건을 기다리는 시간
        const auto straight = *approach;
        const auto follow = [&]() -> bool {
          for (double t = kStep; t < stands; t += kStep) approach->add(arrived + t, over);
          Joints before = over;
          for (int k = stands > 0.0 ? 0 : 1; k <= static_cast<int>(std::lround((kSettle + kSpare) / kStep)); ++k) {
            Joints next;
            if (!arm_.follow(waiting(-kDescend - kSettle + k * kStep), before, next)) return false;
            approach->add(arrived + stands + k * kStep, next), before = std::move(next);
          }
          return approach->fastest() <= kFollow && clear(*approach) && passes(*approach, meet - kDescend - kSettle - stands - arrived, near_by);
        };
        if (!follow()) {
          if (stands <= 0.0) continue;
          stands = 0.0, approach = straight;
          if (!follow()) continue;
        }
        if (!check_.path(arm_.joints(), {approach->points.begin(), approach->points.end()}, with(now, arm_.joints(), from)).empty()) continue;
        auto grasp_motion = descend(meeting, {}, q, now);
        if (!grasp_motion) continue;
        pick.approach = std::move(*approach), pick.grasp = std::move(*grasp_motion);
        pick.close_at = meet, pick.grasp_at = meet - kDescend, pick.start = pick.grasp_at - kSettle - stands - arrived;
        return pick;
      }
    }
  }
  return std::nullopt;
}

std::optional<Pick> PickPlanner::again(const Pick& pick, const BeltItem& item, const Pose& now) const {
  const auto meet = [&](const BeltItem& one) { return along(one.center.translation, one.velocity, pick.close_at - one.time); };
  const auto before = meet(pick.item), after = meet(item);
  const Vector3 moved{after.x - before.x, after.y - before.y, after.z - before.z};
  if (std::hypot(moved.x, moved.y) > 0.08 || std::abs(item.center.translation.z - pick.item.center.translation.z) > 0.015 || std::abs(item.velocity.z) > 0.05) return std::nullopt;
  Pick out = pick;
  out.item = item;
  out.meeting.at.x += moved.x, out.meeting.at.y += moved.y;
  auto grasp = descend(out.meeting, {-moved.x, -moved.y, 0.0}, pick.grasp.points.front(), now);
  if (!grasp) return std::nullopt;
  out.grasp = std::move(*grasp);
  return out;
}

std::optional<Motion> PickPlanner::up(const Joints& from, double by) const {
  auto over = arm_.tip(from);
  over.translation.z += by;
  Joints q;
  return arm_.follow(over, from, q) ? std::optional(Motion::straight(from, q)) : std::nullopt;
}

std::optional<Pick> PickPlanner::still(const Pick& pick, const std::vector<BeltItem>& all_items, const Joints& from, const Pose& now) const {
  const auto seen = std::find_if(all_items.begin(), all_items.end(), [&](const auto& item) { return item.name == pick.item.name; });
  if (seen == all_items.end()) return std::nullopt;
  auto item = *seen;
  auto others = all_items;
  static_cast<void>(aim(item, others));
  if (!fingers_clear(item, pick.meeting.closing, pick.meeting.at.z, lies(*seen) ? others : all_items)) return std::nullopt;
  if (!clear(pick.approach) || !passes(pick.approach, pick.start, beside(item, others))) return std::nullopt;
  if (!check_.path(arm_.joints(), {pick.approach.points.begin(), pick.approach.points.end()}, with(now, arm_.joints(), from)).empty()) return std::nullopt;
  return again(pick, *seen, now);
}

std::optional<Motion> PickPlanner::deliver(const Pick& pick, const Joints& from, const Pose& now) const {
  constexpr double kMargin = 0.01;  // m: 쥔 물건의 둘레
  auto center = pick.item.center;   // 손끝과 만날 때의 자리
  center.translation = along(center.translation, pick.item.velocity, pick.close_at - pick.item.time);
  const auto in_hand = math::compose(math::inverse(Transform{pick.meeting.at, pick.meeting.turn}), center);
  Held held;
  for (int x = -2; x <= 2; ++x) for (int y = -2; y <= 2; ++y) for (int z = -4; z <= 4; ++z)
    held.push_back(math::apply(in_hand, Vector3{(pick.item.size[0] / 2 + kMargin) * x / 2, (pick.item.size[1] / 2 + kMargin) * y / 2, (pick.item.size[2] / 2 + kMargin) * z / 4}));
  const auto carry = [&](const Joints& a, const Joints& b) {
    auto motion = go(a, b, now);
    return motion && clear(*motion, held) ? motion : std::nullopt;
  };
  const auto mine = std::find_if(bins_.begin(), bins_.end(), [&](const Bin& bin) { return bin.takes(pick.item.kind); });
  if (mine == bins_.end()) return std::nullopt;
  const auto over_bin = [&](const Joints& q) {  // 놓으면 통 안으로 떨어진다
    const auto tip = arm_.tip(q);
    return std::all_of(held.begin(), held.end(), [&](const Vector3& p) {
      const auto at = math::apply(tip, p);
      return std::abs(at.x - mine->x) < mine->inside[0] / 2 && std::abs(at.y - mine->y) < mine->inside[1] / 2;
    });
  };
  std::vector<std::pair<double, const Joints*>> near;  // 가까운 것부터
  for (const auto& drop : drops_[static_cast<std::size_t>(mine - bins_.begin())]) if (over_bin(drop)) near.emplace_back(Motion::straight(from, drop).end(), &drop);
  std::sort(near.begin(), near.end());
  for (const auto& [time, drop] : near) if (auto direct = carry(from, *drop)) return direct;
  auto back = carry(from, wait_);
  if (!back) return std::nullopt;
  for (const auto& [time, drop] : near) {
    const auto out = carry(wait_, *drop);
    if (!out) continue;
    const double turned = back->end();
    for (std::size_t i = 1; i < out->points.size(); ++i) back->add(turned + out->times[i], out->points[i]);
    return back;
  }
  return std::nullopt;
}

// 벨트 위, 제 쪽의 가운데에서 물건보다 높이. 지금 자세에서 갈 수 있는 것 중 가까운 것
Joints PickPlanner::find_wait(const Pose& now) const {
  const Joints from = arm_.of(now);
  std::vector<std::pair<double, Joints>> found;
  for (const double tilt : {0.0, 0.35, 0.7}) for (int k = 0; k < 12; ++k) {
    Joints q;
    if (arm_.solve({{(along_[0] + along_[1]) / 2, 0.0, belt_.top + 0.33}, arm_.downward(k * math::kPi / 6, tilt)}, from, q) && scene_.why_invalid(q).empty()) found.emplace_back(Motion::straight(from, q).end(), std::move(q));
  }
  std::sort(found.begin(), found.end());
  for (auto& [time, q] : found) if (go(from, q, now)) return std::move(q);
  throw std::runtime_error("the " + arm_.side() + " arm finds no way to a place to wait above the belt");
}

std::vector<Joints> PickPlanner::find_drops(const Bin& bin, const Pose& now) const {
  // 통은 로봇의 옆 뒤에 있어 손이 똑바로 아래를 못 본다: 통 안의 자리 · 높이 · 손의 방향을 흩어 보고 기다리는 자세에서 곧게 가는 것만. 많아야 한다: 작은 통에 긴 병이 다 들어가는 것은 몇 안 된다
  constexpr double kFromWall = 0.10;  // m: 손끝은 통의 안벽에서 이만큼 안쪽에
  const double wide = bin.inside[0] / 2 - kFromWall, deep = bin.inside[1] / 2 - kFromWall;
  std::mt19937 dice(1);             // 늘 같은 자리들
  const auto between = [&](double low, double high) { return std::uniform_real_distribution<>(low, high)(dice); };
  std::vector<Joints> out;
  for (int i = 0; i < 30000 && out.size() < 100; ++i) {
    Joints over;
    const Transform tip{{bin.x + between(-wide, wide), bin.y + between(-deep, deep), bin.top + between(0.05, 0.35)}, math::multiply(math::from_yaw(between(-math::kPi, math::kPi)), arm_.downward(between(-math::kPi, math::kPi), between(0.0, 1.2)))};
    if (arm_.follow(tip, wait_, over) && go(wait_, over, now)) out.push_back(std::move(over));
  }
  if (out.empty()) throw std::runtime_error("the " + arm_.side() + " arm cannot reach over " + bin.name);
  return out;
}

}  // namespace openarm_recycling
