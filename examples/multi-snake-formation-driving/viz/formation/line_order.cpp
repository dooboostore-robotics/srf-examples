#include "formation/line_order.hpp"

#include <algorithm>
#include <set>

namespace snake_formation {

void LineOrder::set(std::uint64_t robot, int number) {
  if (number > 0) numbers_[robot] = number;
  else numbers_.erase(robot);
}

void LineOrder::leave(std::uint64_t robot) {
  if (numbers_.erase(robot) > 0) reorder({});
}

int LineOrder::append(std::uint64_t robot) {
  numbers_.erase(robot);
  int last = 0;
  for (const auto& [other, number] : numbers_) last = std::max(last, number);
  return numbers_[robot] = last + 1;
}

void LineOrder::reorder(const std::vector<std::uint64_t>& first) {
  auto order = first;
  for (const auto robot : line())
    if (std::find(first.begin(), first.end(), robot) == first.end()) order.push_back(robot);
  numbers_.clear();
  for (const auto robot : order) numbers_.emplace(robot, static_cast<int>(numbers_.size()) + 1);
}

int LineOrder::number(std::uint64_t robot) const {
  const auto found = numbers_.find(robot);
  return found == numbers_.end() ? 0 : found->second;
}

std::vector<std::uint64_t> LineOrder::line() const {
  std::vector<std::uint64_t> out;
  for (const auto& [robot, number] : numbers_) out.push_back(robot);
  std::stable_sort(out.begin(), out.end(), [this](auto a, auto b) { return numbers_.at(a) < numbers_.at(b); });
  return out;
}

std::optional<std::uint64_t> LineOrder::ahead(std::uint64_t robot, const std::function<bool(std::uint64_t)>& driving) const {
  std::optional<std::uint64_t> nearest;
  for (const auto other : line()) {
    if (other == robot) break;
    if (driving(other)) nearest = other;
  }
  return nearest;
}

std::optional<int> LineOrder::twice() const {
  std::set<int> seen;
  for (const auto& [robot, number] : numbers_)
    if (!seen.insert(number).second) return number;
  return std::nullopt;
}

bool LineOrder::from_one() const {
  int next = 0;
  for (const auto robot : line())
    if (numbers_.at(robot) != ++next) return false;
  return next > 0;
}

}  // namespace snake_formation
