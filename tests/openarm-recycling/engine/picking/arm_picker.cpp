#include "engine/picking/arm_picker.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <string>
#include <utility>

#include "engine/seeing/belt_lump.hpp"

namespace openarm_recycling {

namespace {
constexpr double kLook = 0.45;       // s: 내려가기 이만큼 앞에 물건을 다시 본다: 길을 고치고 제어기가 다 보는 데 걸리는 시간
constexpr double kStill = 0.3;       // s: 길이 끝나고 이만큼 지나면 팔이 섰다. 처짐은 선 팔에서 잰다: 가는 팔에서 재면 늦음이 섞인다
constexpr double kPlanning = 0.35;   // s: 길을 찾는 시간. 이보다 늦으면 다시 고른다
constexpr double kSoon = 1.0;        // s: 떠날 때가 이보다 멀면 아직 정하지 않고 잡아만 둔다: 그사이 물건은 구르고, 팔은 다른 것을 집을 수 있다. 만날 자리는 4 cm 걸음이라 느린 캔 (0.05 m/s) 의 한 걸음 0.8 s 보다 길어야 한다
constexpr double kRecheck = 0.4;     // s: 잡아 둔 길을 떠나기 이만큼 앞에 다시 본다
constexpr double kBehind = 0.04;     // m: 집는 길에서 손이 이보다 뒤처지면 무엇에 걸렸다. 밀면 손목이 끝까지 꺾인다
constexpr double kEmpty = 0.0005;    // m: 이보다 더 닫혔으면 쥔 것이 없다. 빈손은 0.0001 안, 찌그러진 병의 접힌 데는 0.0014 부터 (시뮬레이터에서 잰 값)
constexpr double kEasy = 0.075;      // m: 이보다 넓으면 절반이 빈손이다 (시뮬레이터에서 잰 값): 다른 것이 없을 때만
constexpr double kReact = 0.3;       // s: 내려가며 고친 길은 이만큼 뒤부터: 찾고 제어기가 보는 시간과 팔의 늦음
constexpr double kAgain = 0.05;      // s: 고친 뒤 다시 볼 때까지
constexpr double kLanded = 0.025;     // m: 손이 시킨 데보다 이만큼 위에 걸려 있으면 손가락이 물건 위에 앉았다. 손바닥이 닿은 것은 이보다 낮다
constexpr double kStands = 5.0;      // s: 길을 거둔 팔은 이 안에 선다. 아니면 무언가 잘못됐다: 이 팔은 그만둔다
constexpr double kPatience = 4.0;    // s: 통으로 가는 길이 막혔을 때 기다리는 시간
constexpr double kOpens = 0.25;      // s: 손가락이 벌어질 때까지, 미리 셀 때. 정말 놓았는지는 손가락을 본다
constexpr double kFree = 0.004;      // m: 손가락이 쥐고 있던 데서 저마다 이만큼 벌어지면 놓은 것이다
}  // namespace

ArmPicker::ArmPicker(std::string name, ArmClient& arm, const PickPlanner& planner, ItemSource& source, HandEye* eye, SharedMiddle& middle, const PickPlanner* whole, const PickStyle& style) : name_(std::move(name)), arm_(arm), planner_(planner), source_(source), eye_(eye), middle_(middle), whole_(whole), style_(style) {}

void ArmPicker::start() {
  thread_ = std::jthread([this](const std::stop_token& stop) { run(stop); });
}

void ArmPicker::stop() {
  thread_.request_stop();
  if (thread_.joinable()) thread_.join();
}

bool ArmPicker::caught() {
  if (grasping_ && !caught_ && arm_.now() >= going_.start && arm_.now() < arrives_) {
    const auto off = drift();
    caught_ = std::hypot(off.x, off.y, off.z) > kBehind;
  }
  return caught_;
}

void ArmPicker::back_off(const std::stop_token& stop) {
  ++backed_off_, caught_ = false;
  arm_.halt();  // 새 길을 보는 동안에도 더 밀지 않게
  arm_.grip(ArmClient::kOpen);
  at_ = planner_.of(arm_.pose());  // 잰 자리에서: 시킨 자리는 걸린 것의 저쪽에 있다
  const auto up = here().up(at_, arm_.pose());
  if (!up) return refuse("the hand is held back and finds no way up", stop);
  if (!move(*up, stop)) return;
  middle_.stand(this, way({going_}));
  free_at_ = arrives_;
  wait_until(arrives_, stop);
}

bool ArmPicker::wait_until(double time, const std::stop_token& stop) {
  const auto going = [&] { return !stop.stop_requested() && arm_.trouble().empty() && !caught(); };
  while (going() && arm_.now() < time) std::this_thread::sleep_for(std::chrono::milliseconds(2));
  return going();
}

bool ArmPicker::move(const Motion& motion, const std::stop_token& stop, double when) {
  const auto why = arm_.move(motion, when);
  if (why.empty()) {
    at_ = motion.points.back(), going_ = {arm_.left(), motion}, arrives_ = going_.start + motion.end(), grasping_ = false;
    return true;
  }
  if (!arm_.stopped()) refuse(why, stop);
  return false;
}

void ArmPicker::refuse(const std::string& why, const std::stop_token& stop) {
  ++refused_;
  std::printf("[%s] refused: %s\n", name_.c_str(), why.c_str()), std::fflush(stdout);
  arm_.halt();  // 새 길이 거절돼도 제어기는 앞의 길을 끝까지 간다: 세우고, 선 것을 본 다음 거기서 다시 계획한다
  const double began = arm_.now();
  while (!stop.stop_requested() && !arm_.stopped() && (arm_.now() < began + 1.0 || !arm_.still())) {
    if (arm_.now() > began + kStands) throw std::runtime_error("the arm still moves " + std::to_string(static_cast<int>(kStands)) + " s after its path was cancelled");
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  if (!arm_.stopped()) at_ = arm_.resume(), arrives_ = arm_.now(), stand();
}

void ArmPicker::run(const std::stop_token& stop) {
  std::string why;
  try {
    work(stop);
    why = arm_.trouble();
  } catch (const std::exception& error) {  // 제어기의 App 이 사라졌다 …
    why = error.what();
    arm_.halt();
  }
  if (!why.empty() && arm_.ready()) {  // 여기서 끝난 팔도 다른 팔의 길에 있다
    for (const double end = arm_.now() + kStands; !stop.stop_requested() && !arm_.still() && arm_.now() < end;) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    at_ = planner_.of(arm_.pose()), stand();
  }
  if (!why.empty()) ++stopped_, std::printf("[%s] ends: %s\n", name_.c_str(), why.c_str()), std::fflush(stdout);
}

void ArmPicker::work(const std::stop_token& stop) {
  while (!arm_.ready()) if (!wait_until(arm_.now() + 0.05, stop)) return;
  arm_.measure_sag();
  at_ = arm_.begin();
  stand();
  arm_.grip(ArmClient::kOpen);
  while (!stop.stop_requested()) {
    if (arm_.stopped()) break;  // 풀리는 순간 팔이 저절로 가면 안 된다
    if (const auto why = arm_.trouble(); !why.empty()) refuse(why, stop);
    if (caught()) back_off(stop);
    auto pick = depart(stop);
    Doing stands = Doing::Keeps;
    if (!pick && !kept_) doing_ = Doing::Plans, pick = choose(stands, free_at_);
    if (pick) {
      kept_.reset();
      const double began = arm_.now();
      carry_out(*pick, stop);
      worked_ += arm_.now() - began;
      continue;
    }
    if (!kept_ && at_ != planner_.wait()) {
      const auto back = here().back(at_, planner_.wait(), arm_.pose());
      const double leaves = std::max(free_at_, arm_.soonest(back ? back->end() : 0.0));
      if (back && enter(onward({leaves, *back})) && move(*back, stop, leaves)) {
        doing_ = Doing::Returns;
        if (wait_until(going_.start, stop)) middle_.stand(this, way({going_})), wait_until(arrives_, stop);
      }
    }
    doing_ = stands;
    wait_until(arm_.now() + 0.1, stop);
  }
}

ArmWay ArmPicker::way(const std::vector<ArmWay::Leg>& legs) const {
  return {planner_.joints(), legs, [&](const srf_manipulation::Joints& q) { return whole_ != nullptr && !planner_.allows(q); }};
}

std::vector<ArmWay::Leg> ArmPicker::onward(ArmWay::Leg leg) const {
  if (arm_.now() >= arrives_) return {std::move(leg)};
  return {going_, std::move(leg)};
}

bool ArmPicker::enter(const Pick& pick) {
  auto legs = onward({pick.start, pick.approach});
  legs.push_back({pick.grasp_at, pick.grasp});
  return enter(legs);
}

bool ArmPicker::enter(const std::vector<ArmWay::Leg>& legs) {
  if (middle_.enter(this, way(legs), arm_.now(), planner_.apart(arm_.pose()))) return true;
  return ++yielded_, false;
}

void ArmPicker::stand() {
  Motion here;
  here.add(0.0, at_);
  middle_.stand(this, way({{arm_.now(), here}}));
}

std::optional<Pick> ArmPicker::depart(const std::stop_token& stop) {
  if (!kept_ || arm_.now() < kept_->pick.start - kSoon) return std::nullopt;
  const auto kept = *std::exchange(kept_, std::nullopt);
  if (arm_.now() < kept.pick.start - kRecheck && !wait_until(kept.pick.start - kRecheck, stop)) return std::nullopt;
  auto pick = at_ == kept.from ? kept.planner->still(kept.pick, source_.items(), at_, arm_.pose()) : std::nullopt;
  if (!pick || arm_.late(pick->start) || !enter(*pick)) return ++dropped_, std::nullopt;
  if (kept.planner == whole_) ++into_middle_;
  return ++kept_picks_, pick;
}

std::vector<BeltItem> ArmPicker::wanted(std::vector<BeltItem> items) const {
  std::erase_if(items, [&](const auto& item) { return !planner_.takes(item.kind) || !here().near(item) || (item.name == last_ && !style_.retry); });
  std::sort(items.begin(), items.end(), [](const auto& a, const auto& b) { return a.center.translation.x > b.center.translation.x; });
  std::stable_partition(items.begin(), items.end(), [&](const auto& item) { return planner_.narrowest(item).value_or(1.0) < kEasy; });
  return items;
}

std::optional<Pick> ArmPicker::choose(Doing& why, double free) {
  const auto items = source_.items();
  const auto pose = arm_.pose();
  const auto order = wanted(items);
  why = order.empty() ? Doing::NoItem : std::none_of(order.begin(), order.end(), [&](const auto& item) { return planner_.narrowest(item).has_value(); }) ? Doing::TooWide : Doing::NoWay;
  const bool inside = !planner_.allows(at_);  // 가운데에 서 있으면 제 쪽만의 길은 처음부터 안 된다
  for (const bool daring : {false, true}) {  // 제대로 쥘 길이 하나도 없을 때만 놓칠 만한 것으로 간다
    if (daring && !style_.retry && !style_.thin && !style_.crests) break;
    for (const auto& item : order) {
      if (!daring && item.name == last_) continue;
      const auto soon = [&](const PickPlanner& planner) {
        auto pick = planner.pick(item, items, at_, pose, std::max(free, arm_.now() + kPlanning), style_.early && &planner == &planner_, daring);  // 가운데에서는 안 기다린다
        if (!pick || arm_.late(pick->start)) return std::optional<Pick>();
        if (free <= arm_.now() && pick->start < arm_.now() + kSoon) return pick;
        if (style_.keep && !daring) kept_ = {*pick, &planner, at_};
        return std::optional<Pick>();
      };
      for (const auto* planner : {&planner_, whole_}) {
        if (planner == nullptr || (planner == &planner_ && inside)) continue;
        if (auto pick = soon(*planner)) {
          if (enter(*pick)) return into_middle_ += planner == whole_, pick;
          why = Doing::OtherArm;
        }
        if (kept_) return why = Doing::Keeps, std::nullopt;
      }
    }
  }
  return std::nullopt;
}

srf_engine::msgs::Vector3 ArmPicker::drift() const {
  const auto pose = arm_.pose();
  const auto told = here().tip(going_.motion.at(arm_.now() - going_.start)).translation, is = here().tip(here().of(pose)).translation;
  return {told.x - is.x, told.y - is.y, told.z - is.z};
}

std::optional<BeltItem> ArmPicker::see(const std::string& name, double closing) const {
  constexpr double kSame = 0.03;  // m: 아는 자리에서 이보다 멀면 다른 것을 본 것이다
  const auto items = source_.items();
  const auto found = std::find_if(items.begin(), items.end(), [&](const auto& item) { return item.name == name; });
  if (found == items.end()) return std::nullopt;
  auto item = *found;
  const auto picture = eye_ != nullptr ? eye_->look() : std::nullopt;
  if (!picture) return item;
  auto& at = item.center.translation;
  const double later = picture->time - item.time;
  at.x += item.velocity.x * later, at.y += item.velocity.y * later, item.time = picture->time;
  const auto lump = BeltLump::find(*picture, at, closing, planner_.belt().top, picture->hand, arm_.finger());
  if (!lump) return item;
  const double c = std::cos(closing), s = std::sin(closing), dx = lump->center.x - at.x, dy = lump->center.y - at.y;
  const double wide = lump->wide_seen ? dx * c + dy * s : 0.0, along = lump->along_seen ? dy * c - dx * s : 0.0;  // 양 끝이 보인 쪽만
  if (std::hypot(wide, along) < kSame) at.x += wide * c - along * s, at.y += wide * s + along * c;
  return item;
}

bool ArmPicker::correct(Pick& pick) {
  const auto seen = see(pick.item.name, pick.meeting.closing);
  if (!seen) return true;  // 손에 가렸다: 알던 대로 간다
  const double since = arm_.now() - pick.grasp_at;
  const auto better = here().correct(pick, *seen, drift(), since + kReact, arm_.pose());
  if (!better) return false;
  const auto [start, rest] = better->grasp.after(since + kReact);
  if (arm_.late(better->grasp_at + start) || !enter({{better->grasp_at, better->grasp}}) || !arm_.move(rest, better->grasp_at + start).empty()) return !arm_.stopped();  // 하던 길을 그대로 간다
  pick = *better, going_ = {better->grasp_at, better->grasp}, at_ = rest.points.back(), ++corrected_;
  return true;
}

void ArmPicker::carry_out(const Pick& planned, const std::stop_token& stop) {
  auto& count = counts_[planned.item.kind];
  doing_ = Doing::Goes;
  if (arm_.now() > arrives_ + kStill) arm_.measure_sag();
  arm_.grip(ArmClient::kOpen);
  if (!move(planned.approach, stop, planned.start) || !wait_until(planned.grasp_at - kLook, stop)) return;
  // 그새 구르거나 밀렸으면 고쳐 내려간다
  const auto seen = see(planned.item.name, planned.meeting.closing);
  auto pick = seen ? here().again(planned, *seen, arm_.pose()) : std::nullopt;
  if (!pick || arm_.late(pick->grasp_at) || !enter(*pick)) {
    ++count.gone;
    stand();
    return;
  }
  last_ = pick->item.name;
  source_.tried(last_);
  ++count.tried;
  if (!move(pick->grasp, stop, pick->grasp_at)) return;
  grasping_ = true;
  if (!wait_until(pick->grasp_at, stop)) return;
  doing_ = Doing::Descends;
  while (arm_.now() + kReact < pick->close_at && correct(*pick)) if (!wait_until(arm_.now() + kAgain, stop)) return;
  if (!wait_until(pick->close_at, stop)) return;
  const double lifted = pick->grasp_at + pick->grasp.end();
  if (drift().z < -kLanded) {  // 닫아 봐야 빈손이다. 드는 길은 그대로 가고, 거기서 고쳐 한 번 더
    ++count.landed;
    if (std::exchange(landed_, last_) != last_) last_.clear();
    free_at_ = lifted;
    return;
  }
  arm_.grip(0.0), doing_ = Doing::Closes;
  auto bring = here().deliver(*pick, at_, arm_.pose());
  if (!wait_until(pick->lift_at, stop)) return;
  doing_ = Doing::Lifts;
  if (!wait_until(lifted - kLook, stop)) return;  // 손은 다 닫혔다
  if (arm_.finger() < kEmpty) {
    ++count.empty;
    arm_.grip(ArmClient::kOpen);
    free_at_ = lifted;
    return;
  }
  const bool wide = planner_.narrowest(pick->item).value_or(1.0) >= kEasy;
  const double falls = wide ? 0.6 : 0.1;  // s: 벌어진 뒤 떨어질 때까지
  double leaves = std::max(lifted, arm_.soonest());
  const auto enters = [&] { return bring && enter(onward({leaves, *bring})); };
  bool free = enters();
  for (const double until = lifted + kPatience; !free && arm_.now() < until; leaves = std::max(lifted, arm_.soonest()), bring = here().deliver(*pick, at_, arm_.pose()), free = enters()) {  // 다른 팔이 비킬 때까지
    if (arm_.now() > lifted) doing_ = Doing::OtherArm;
    if (!wait_until(arm_.now() + 0.1, stop)) return;
  }
  if (free && move(*bring, stop, leaves)) {
    leaves = going_.start;  // 길을 찾느라 늦었으면 이제야 떠난다: 놓을 때도 그만큼 뒤다
    if (!wait_until(leaves, stop)) return;
    doing_ = Doing::Carries;
    middle_.stand(this, way({{leaves, *bring}}));  // 다 들었다: 그 자리는 이제 떠난다
    const double opens = wide ? arrives_ : leaves + here().opens(pick->item.kind, *bring);  // 넓은 것은 늦게 떨어진다: 통 위에 선 뒤에
    free_at_ = opens + kOpens + falls;
    Doing why;
    static_cast<void>(choose(why, free_at_));  // 가는 동안 다음 것을 정해 둔다 (kept_)
    while (arm_.now() < opens && arm_.finger() >= kEmpty) if (!wait_until(std::min(opens, arm_.now() + 0.05), stop)) return;
    if (arm_.finger() < kEmpty) {  // 옮기다 놓쳤다: 통 위에서 기다릴 것이 없다
      ++count.lost;
      arm_.grip(ArmClient::kOpen);
      free_at_ = arrives_;
      return;
    }
    ++count.brought;
  } else {
    ++count.stuck;
  }
  let_go(falls, stop);  // 길이 없으면 벨트 위에서 놓는다: 다음 로봇이 집는다
}

void ArmPicker::let_go(double falls, const std::stop_token& stop) {
  constexpr double kPatient = 1.0;  // s: 이만큼 기다려도 안 벌어지면 그냥 간다
  doing_ = Doing::LetsGo;
  const double began = arm_.now(), held = arm_.finger();
  arm_.grip(ArmClient::kOpen);
  while (arm_.finger() < held + kFree && arm_.now() < began + kPatient) if (!wait_until(arm_.now() + 0.01, stop)) return;
  free_at_ = std::max(arrives_, arm_.now() + falls);
  wait_until(free_at_, stop);
}

}  // namespace openarm_recycling
