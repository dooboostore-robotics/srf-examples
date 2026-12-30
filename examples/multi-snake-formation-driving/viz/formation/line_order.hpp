#pragma once
// 줄의 순서: 로봇마다 번호 하나 (1 = 선두). 빠지면 뒤가 한꺼번에 당겨지고, 새로 오는 로봇은 맨 뒤다
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <vector>

namespace snake_formation {

class LineOrder {
 public:
  void set(std::uint64_t robot, int number);  // 사람이 고른 번호 그대로 (출발 전). 0 = 줄에 없다
  void leave(std::uint64_t robot);            // 줄에서 빠지고 뒤가 당겨진다
  int append(std::uint64_t robot);            // 맨 뒤 번호
  void reorder(const std::vector<std::uint64_t>& first);  // first 가 이 차례로 앞에, 나머지는 하던 차례로 그 뒤에
  [[nodiscard]] int number(std::uint64_t robot) const;    // 0 = 줄에 없다
  [[nodiscard]] std::vector<std::uint64_t> line() const;  // 번호 차례
  [[nodiscard]] std::optional<std::uint64_t> ahead(std::uint64_t robot, const std::function<bool(std::uint64_t)>& driving) const;  // 앞에서 달리는 로봇 가운데 가장 가까운 번호
  [[nodiscard]] std::optional<int> twice() const;  // 둘이 가진 번호
  [[nodiscard]] bool from_one() const;             // 1 부터 빠짐없이

 private:
  std::map<std::uint64_t, int> numbers_;
};

}  // namespace snake_formation
