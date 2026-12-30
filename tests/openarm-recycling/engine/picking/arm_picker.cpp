#include "engine/picking/arm_picker.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <exception>
#include <utility>

#include "engine/picking/held_item.hpp"

namespace openarm_recycling {

namespace {
constexpr double kLook = 0.1;        // s: 내려가기 이만큼 앞에 물건을 다시 본다
constexpr double kLead = 0.05;       // s: 목표를 보내고 팔이 따라 움직일 때까지
constexpr double kPlanning = 0.35;   // s: 길을 찾는 시간. 이보다 늦으면 다시 고른다
constexpr double kSoon = 1.0;        // s: 떠날 때가 이보다 멀면 아직 정하지 않고 잡아만 둔다: 그사이 물건은 구르고, 팔은 다른 것을 집을 수 있다. 만날 자리는 4 cm 걸음이라 느린 캔 (0.05 m/s) 의 한 걸음 0.8 s 보다 길어야 한다
constexpr double kRecheck = 0.25;    // s: 잡아 둔 길을 떠나기 이만큼 앞에 다시 본다
constexpr double kPatience = 4.0;    // s: 통으로 가는 길이 막혔을 때 기다리는 시간
constexpr double kStands = 5.0;      // s: 길을 거둔 팔은 이 안에 선다. 아니면 무언가 잘못됐다: 이 팔은 그만둔다
}  // namespace

ArmPicker::ArmPicker(std::string name, ArmClient& arm, const PickPlanner& planner, ItemSource& source, SharedMiddle& middle, const PickPlanner* whole, const PickStyle& style, PolicyReach* reach) : name_(std::move(name)), arm_(arm), planner_(planner), source_(source), middle_(middle), whole_(whole), style_(style), reach_(reach) {}

void ArmPicker::start() {
  thread_ = std::jthread([this](const std::stop_token& stop) { run(stop); });
}

void ArmPicker::stop() {
  thread_.request_stop();
  if (thread_.joinable()) thread_.join();
}

bool ArmPicker::wait_until(double time, const std::stop_token& stop) const {
  const auto going = [&] { return !stop.stop_requested() && arm_.trouble().empty(); };
  while (going() && arm_.now() < time) std::this_thread::sleep_for(std::chrono::milliseconds(2));
  return going();
}

bool ArmPicker::move(const Motion& motion, const std::stop_token& stop) {
  const auto why = arm_.move(motion);
  if (why.empty()) {
    at_ = motion.points.back(), arrives_ = arm_.now() + motion.end();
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
  if (!arm_.stopped()) at_ = arm_.resume();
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
  for (const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(kStands); middle_.held_by(this) && !arm_.still() && !stop.stop_requested() && std::chrono::steady_clock::now() < until;) std::this_thread::sleep_for(std::chrono::milliseconds(2));  // 막 멈춘 팔은 아직 흔들린다
  if (middle_.held_by(this) && arm_.still() && planner_.allows(planner_.of(arm_.pose()))) middle_.give_back(this);  // 가운데에서 선 팔은 빌린 채로 끝난다: 다른 팔이 들어오면 부딪친다
  if (!why.empty()) ++stopped_, std::printf("[%s] ends: %s\n", name_.c_str(), why.c_str()), std::fflush(stdout);
}

void ArmPicker::work(const std::stop_token& stop) {
  while (!arm_.ready()) if (!wait_until(arm_.now() + 0.05, stop)) return;
  arm_.measure_sag();
  at_ = arm_.begin();
  arm_.grip(ArmClient::kOpen);
  while (!stop.stop_requested()) {
    if (arm_.stopped()) break;  // 풀리는 순간 팔이 저절로 가면 안 된다
    if (const auto why = arm_.trouble(); !why.empty()) refuse(why, stop);
    leave_middle();  // 멈춘 팔은 여기까지 안 온다: 빌린 채로 끝난다
    auto pick = depart(stop);
    if (!pick) pick = choose();
    if (pick) {
      kept_.reset();
      const double began = arm_.now();
      reach_ != nullptr ? reach_out(*pick, stop) : carry_out(*pick, stop);
      worked_ += arm_.now() - began;
      continue;
    }
    if (!kept_ && at_ != planner_.wait()) {
      const auto back = here().go(at_, planner_.wait(), arm_.pose());
      if (back && move(*back, stop)) wait_until(arm_.now() + back->end(), stop);
    }
    wait_until(arm_.now() + 0.1, stop);
  }
}

void ArmPicker::leave_middle() {
  constexpr double kArrived = 0.3;  // s: 팔은 시킨 것보다 0.14 s 늦는다
  if (middle_.held_by(this) && arm_.now() > arrives_ + kArrived && planner_.allows(at_) && planner_.allows(planner_.of(arm_.pose()))) middle_.give_back(this);
}

std::optional<Pick> ArmPicker::depart(const std::stop_token& stop) {
  if (!kept_ || arm_.now() < kept_->pick.start - kSoon) return std::nullopt;
  const auto kept = *std::exchange(kept_, std::nullopt);
  if (arm_.now() < kept.pick.start - kRecheck && !wait_until(kept.pick.start - kRecheck, stop)) return std::nullopt;
  auto pick = at_ == kept.from ? kept.planner->still(kept.pick, source_.items(), at_, arm_.pose()) : std::nullopt;
  if (!pick || arm_.now() >= pick->start || (kept.planner == whole_ && !middle_.borrow(this))) return ++dropped_, std::nullopt;
  if (kept.planner == whole_) ++borrowed_;
  return ++kept_picks_, pick;
}

std::vector<BeltItem> ArmPicker::wanted(std::vector<BeltItem> items) const {
  std::erase_if(items, [&](const auto& item) { return !planner_.takes(item.kind) || !planner_.near(item) || (item.name == last_ && !style_.retry); });
  std::sort(items.begin(), items.end(), [](const auto& a, const auto& b) { return a.center.translation.x > b.center.translation.x; });
  return items;
}

std::optional<Pick> ArmPicker::choose() {
  if (kept_) return std::nullopt;  // 정했다: 더 나은 것을 찾지 않는다
  const auto items = source_.items();
  const auto pose = arm_.pose();
  const auto order = wanted(items);
  for (const bool daring : {false, true}) {  // 제대로 쥘 길이 하나도 없을 때만 놓칠 만한 것으로 간다
    if (daring && !style_.retry && !style_.thin && !style_.crests) break;
    for (const auto& item : order) {
      if (!daring && item.name == last_) continue;
      const auto soon = [&](const PickPlanner& planner) {
        auto pick = planner.pick(item, items, at_, pose, arm_.now() + kPlanning, style_.early && &planner == &planner_, daring);  // 가운데를 빌린 채로는 안 기다린다
        if (!pick || arm_.now() >= pick->start) return std::optional<Pick>();
        if (pick->start < arm_.now() + kSoon) return pick;
        if (style_.keep && !daring && !middle_.held_by(this)) kept_ = {*pick, &planner, at_};
        return std::optional<Pick>();
      };
      if (auto pick = soon(here())) return pick;
      if (kept_) return std::nullopt;
      if (!middle_.free()) continue;
      if (auto pick = soon(*whole_); pick && middle_.borrow(this)) return ++borrowed_, pick;
      if (kept_) return std::nullopt;
    }
  }
  return std::nullopt;
}

void ArmPicker::carry_out(const Pick& planned, const std::stop_token& stop) {
  auto& count = counts_[planned.item.kind];
  if (!wait_until(planned.start, stop)) return;
  arm_.grip(ArmClient::kOpen);
  if (!move(planned.approach, stop) || !wait_until(planned.grasp_at - kLook, stop)) return;
  // 그새 구르거나 밀렸으면 고쳐 내려간다
  const auto items = source_.items();
  const auto seen = std::find_if(items.begin(), items.end(), [&](const auto& item) { return item.name == planned.item.name; });
  const auto pick = seen != items.end() ? here().again(planned, *seen, arm_.pose()) : std::nullopt;
  if (!pick) {
    ++count.gone;
    return;
  }
  if (!wait_until(pick->grasp_at - kLead, stop)) return;
  last_ = pick->item.name;
  source_.tried(last_);
  ++count.tried;
  arm_.measure_sag();
  if (!move(pick->grasp, stop) || !wait_until(pick->close_at, stop)) return;
  arm_.grip(0.0);
  auto way = here().deliver(*pick, at_, arm_.pose());
  if (!wait_until(pick->grasp_at + pick->grasp.end(), stop)) return;
  if (arm_.finger() < ArmClient::kEmpty) {
    ++count.empty;
    arm_.grip(ArmClient::kOpen);
    return;
  }
  bring(*pick, std::move(way), count, stop);
}

void ArmPicker::rise(const std::stop_token& stop) {
  constexpr std::array kUps{0.15, 0.08, 0.04};  // m: 규칙의 길 찾기는 벨트에 이렇게 가까운 자리에서는 시작하지 못한다
  constexpr double kTries = 10.0;               // s: 다른 팔이 비키기를 기다리는 몫까지
  for (const double until = arm_.now() + kTries; !stop.stop_requested() && !arm_.stopped() && arm_.now() < until; wait_until(arm_.now() + 0.2, stop)) {
    if (const auto why = arm_.trouble(); !why.empty()) refuse(why, stop);
    arm_.measure_sag();
    std::optional<Motion> way;
    for (std::size_t i = 0; i < kUps.size() && !way; ++i) way = here().up(at_, kUps[i]);
    if (way && (!move(*way, stop) || !wait_until(arm_.now() + way->end(), stop))) continue;
    if (here().go(at_, planner_.wait(), arm_.pose())) return;
    if (!way) continue;
    const auto back = Motion::straight(at_, planner_.wait());  // 제 자리 밖에 나가 있으면 규칙은 거기서 시작하지 않는다. 벨트 위로는 올라왔고, 두 팔의 충돌은 제어기가 본다
    if (move(back, stop) && wait_until(arm_.now() + back.end(), stop)) return;
  }
  if (!stop.stop_requested() && !arm_.stopped()) throw std::runtime_error("no way back from where the policy left the arm");
}

void ArmPicker::reach_out(Pick pick, const std::stop_token& stop) {
  constexpr double kSettle = 0.15;  // s: 마지막 걸음이 닿고, 제어기의 상태 (10 Hz) 가 그것을 말할 때까지
  if (!wait_until(pick.start, stop)) return;
  auto& count = counts_[pick.item.kind];
  arm_.grip(ArmClient::kOpen);
  last_ = pick.item.name;
  source_.tried(last_);
  ++count.tried;
  const auto end = reach_->run(last_, stop);
  if (end == PolicyReach::End::Stopped) return;
  for (const double until = arm_.now() + kSettle; arm_.now() < until; arm_.skip_refused()) {  // 마지막 걸음이 거절됐어도 쥔 것은 통으로 간다
    if (!wait_until(until, stop) && (stop.stop_requested() || arm_.stopped())) return;
  }
  at_ = arm_.begin();
  if (end == PolicyReach::End::Missed) {
    ++count.empty;
    arm_.grip(ArmClient::kOpen);
    rise(stop);
    return;
  }
  const auto tip = here().tip(at_);
  const auto items = source_.items();
  const bool seen = std::any_of(items.begin(), items.end(), [&](const auto& item) { return item.name == last_; });
  pick.item.velocity = {}, pick.item.center.translation = tip.translation;  // 벨트 옆으로 들려 나가 안 보이면 시킨 것이 손끝에 있다고 안다
  if (const auto held = HeldItem::find(tip.translation, items, last_)) pick.item = *held, pick.item.velocity = {};
  else if (seen) pick.item.kind.clear();  // 시킨 것은 딴 데 있고, 든 것은 모르는 것이다
  if (pick.item.name != last_ || pick.item.kind.empty()) ++count.other;
  pick.close_at = pick.item.time;
  pick.meeting.at = tip.translation, pick.meeting.turn = tip.rotation;  // 길을 찾는 쪽은 쥔 물건이 손 안 어디에 있는지 만난 자리로 안다
  if (planner_.takes(pick.item.kind)) {
    bring(pick, here().deliver(pick, at_, arm_.pose()), count, stop);
  } else {  // 이 팔의 통이 없다: 벨트에 도로 놓는다
    ++count.stuck;
    let_go(stop);
  }
  if (!stop.stop_requested() && !arm_.stopped() && at_ != planner_.wait() && !here().go(at_, planner_.wait(), arm_.pose())) rise(stop);
}

void ArmPicker::bring(const Pick& pick, std::optional<Motion> bring, PickCount& count, const std::stop_token& stop) {
  arm_.measure_sag();
  for (const double until = arm_.now() + kPatience; !bring && arm_.now() < until && wait_until(arm_.now() + 0.2, stop);) bring = here().deliver(pick, at_, arm_.pose());  // 다른 팔이 비킬 때까지
  if (bring && move(*bring, stop)) {
    if (!wait_until(arm_.now() + bring->end(), stop)) return;
    arm_.finger() < ArmClient::kEmpty ? ++count.lost : ++count.brought;
  } else {
    ++count.stuck;
  }
  let_go(stop);  // 길이 없으면 벨트 위에서 놓는다: 다음 로봇이 집는다
}

void ArmPicker::let_go(const std::stop_token& stop) {
  constexpr double kFree = 0.008, kFall = 0.2, kLongest = 1.5;  // m: 쥔 자리보다 이만큼 벌어지면 놓인 것. s: 손에서 빠져 떨어질 때까지 · 안 벌어져도 여기까지만
  const double past = std::min(arm_.finger() + kFree, ArmClient::kOpen - 0.002);
  arm_.grip(ArmClient::kOpen);
  for (const double until = arm_.now() + kLongest; arm_.finger() < past && arm_.now() < until;) if (!wait_until(arm_.now() + 0.01, stop)) return;
  wait_until(arm_.now() + kFall, stop);
}

}  // namespace openarm_recycling
