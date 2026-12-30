#include "camera/seen_items.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace openarm_recycling {

std::string SeenItems::Seen::kind() const {
  return std::max_element(votes.begin(), votes.end(), [](const auto& a, const auto& b) { return a.second.sum < b.second.sum; })->first;
}

bool SeenItems::named(const std::string& name) const {
  return std::any_of(seen_.begin(), seen_.end(), [&](const auto& one) { return one.second.name == name; });
}

void SeenItems::add(const BeltItem& item, const std::string& said, double score) {
  const std::lock_guard lock(mutex_);
  auto& seen = seen_[item.name];
  if (seen.name.empty()) {
    std::string name = item.name;
    double nearest = kSame;
    if (before_ != nullptr) for (const auto& told : before_->passed_on(item.time)) {
      const double off = std::hypot(told.center.translation.x - item.center.translation.x, told.center.translation.y - item.center.translation.y);
      if (off < nearest && !named(told.name)) nearest = off, name = told.name;
    }
    if (name != item.name) ++matched_, mixed_up_ += !name.ends_with("/" + item.name);
    seen.name = name, seen.truth = item.kind, seen.first = item;
  }
  seen.last = item;
  auto& vote = seen.votes[said];
  vote.sum += score, vote.best = std::max(vote.best, score);
}

void SeenItems::in_picture(const std::string& name) {
  const std::lock_guard lock(mutex_);
  ++pictures_[name];
}

void SeenItems::tried(const std::string& name) {
  const std::lock_guard lock(mutex_);
  for (auto& [truth, seen] : seen_) if (seen.name == name) seen.tried = true;
}

std::vector<BeltItem> SeenItems::items(std::vector<BeltItem> known, double now) const {
  std::vector<BeltItem> out;
  const std::lock_guard lock(mutex_);
  for (auto& item : known) {
    const auto seen = seen_.find(item.name);
    if (seen == seen_.end() || seen->second.score() < sure_) continue;
    item.kind = seen->second.kind(), item.name = seen->second.name;
    out.push_back(std::move(item));
  }
  if (before_ != nullptr) for (auto& told : before_->passed_on(now)) if (told.center.translation.x < x_ - kInView && !named(told.name)) out.push_back(std::move(told));
  return out;
}

std::vector<BeltItem> SeenItems::passed_on(double now) const {
  std::vector<BeltItem> out;
  const std::lock_guard lock(mutex_);
  for (const auto& [truth, seen] : seen_) {
    const double watched = seen.last.time - seen.first.time;
    if (seen.tried || watched < kWatched || seen.score() < sure_) continue;
    auto item = seen.last;
    item.velocity = {(item.center.translation.x - seen.first.center.translation.x) / watched, 0.0, 0.0};  // 옆으로 구르던 것은 난간에서 멎는다
    item.center.translation.x += item.velocity.x * (now - item.time), item.time = now;
    item.kind = seen.kind(), item.name = robot_ + "/" + seen.name;
    out.push_back(std::move(item));
  }
  return out;
}

std::string SeenItems::report() const {
  const std::lock_guard lock(mutex_);
  std::map<std::string, int> said;
  std::vector<double> ahead;  // m: 처음 들은 때 로봇의 가운데까지
  for (const auto& [name, seen] : seen_) ++said[seen.truth + " as " + seen.kind()], ahead.push_back(x_ - seen.first.center.translation.x);
  const auto never = std::count_if(pictures_.begin(), pictures_.end(), [&](const auto& one) { return one.second >= 5 && !seen_.contains(one.first); });
  std::string out = "items";
  for (const auto& [text, count] : said) out += " " + text + " " + std::to_string(count) + ",";
  out += " never named " + std::to_string(never) + ",";
  if (!ahead.empty()) {
    std::nth_element(ahead.begin(), ahead.begin() + static_cast<std::ptrdiff_t>(ahead.size() / 2), ahead.end());
    char text[64];
    std::snprintf(text, sizeof(text), " first named %.2f m before the robot (median),", ahead[ahead.size() / 2]);
    out += text;
  }
  if (before_ != nullptr) out += " told by the robot before and met " + std::to_string(matched_) + ", another item taken for it " + std::to_string(mixed_up_) + ",";
  out.pop_back();
  return out;
}

}  // namespace openarm_recycling
