#pragma once
// 카메라가 본 물건들의 기억: 무엇이라고 들었나, 어디로 가고 있나. 앞 로봇이 본 것은 그때의 빠르기로 옮겨 가며 믿는다
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "engine/picking/belt_item.hpp"

namespace openarm_recycling {

class SeenItems {
 public:
  // robot: 이 카메라의 로봇, x: 그 가운데, sure: 집어도 되는 점수 (한 번은 이만큼 확실하게 들어야 한다), before: 벨트의 앞쪽 로봇이 본 것 (없으면 nullptr). 이것보다 오래 산다
  SeenItems(std::string robot, double x, double sure, const SeenItems* before) : robot_(std::move(robot)), x_(x), sure_(sure), before_(before) {}

  void add(const BeltItem& item, const std::string& said, double score);  // item 을 보고 said 라고 들었다
  void in_picture(const std::string& name);                                // 그림 안에 있었다 (들었든 못 들었든)
  void tried(const std::string& name);                                     // 손이 건드렸다: 뒤 로봇에게 더 말하지 않는다
  // known 가운데 확실히 들은 것에, 앞 로봇에게 들은 것을 더한다. 제 카메라가 볼 자리까지 온 것은 제가 본 것만 믿는다
  [[nodiscard]] std::vector<BeltItem> items(std::vector<BeltItem> known, double now) const;
  [[nodiscard]] std::vector<BeltItem> passed_on(double now) const;  // 뒤 로봇에게: 건드리지 않고 보낸 것이 지금 있을 자리
  [[nodiscard]] std::string report() const;                         // 진짜 종류 → 들은 종류마다 몇 개 (영어)

 private:
  static constexpr double kInView = 0.2;   // m: 로봇의 가운데에서 이만큼 앞이면 제 카메라가 봤어야 한다 (여기부터 벨트의 폭이 다 그림에 든다)
  static constexpr double kSame = 0.1;     // m: 앞 로봇이 말한 자리에서 이 안에 있으면 그 물건이다
  static constexpr double kWatched = 1.0;  // s: 이보다 짧게 본 것은 빠르기를 모른다
  struct Seen {
    std::string truth, name;  // name: 이 물건을 부르는 이름. 앞 로봇에게 들은 것이면 그 이름 그대로 둔다: 집으러 가던 팔이 잃지 않는다
    BeltItem first, last;
    struct Vote {
      double sum = 0.0, best = 0.0;
    };
    std::map<std::string, Vote> votes;  // 종류 → 들은 점수들
    bool tried = false;
    [[nodiscard]] std::string kind() const;
    [[nodiscard]] double score() const { return votes.at(kind()).best; }
  };
  [[nodiscard]] bool named(const std::string& name) const;

  const std::string robot_;
  const double x_, sure_;
  const SeenItems* before_;
  mutable std::mutex mutex_;
  std::map<std::string, Seen> seen_;  // 시뮬레이터의 이름으로
  std::map<std::string, int> pictures_;
  int matched_ = 0, mixed_up_ = 0;    // mixed_up: 앞 로봇이 말한 것과 다른 물건을 그것으로 알았다
};

}  // namespace openarm_recycling
