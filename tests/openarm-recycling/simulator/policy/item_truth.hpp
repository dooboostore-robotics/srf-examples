#pragma once
// 시뮬레이터가 아는 물건의 정답을 teacher 정책의 관측으로 (ml/rl_pick/env.py 의 뒷부분). 로봇에 올라갈 정책은 이것을 못 본다
#include <array>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "engine/policy/pick_sight.hpp"
#include "items/line_item.hpp"
#include "srf_simulator/world.hpp"

namespace openarm_recycling {

class ItemTruth : public PickSight {
 public:
  void update(const srf_simulator::World& world, const std::vector<LineItem>& items);  // 시뮬레이션 스레드에서 걸음마다
  [[nodiscard]] std::vector<float> see(const std::string& item, const HandView& hand, double left) const override;
  [[nodiscard]] std::size_t size() const override { return 28; }

 private:
  struct Seen {
    srf_engine::msgs::Vector3 center, x_axis, z_axis, velocity, spin;  // 월드 좌표. 축은 물건의 것
    std::array<double, 3> half{};                            // m
    bool round = false;
    double mass = 0.0;
    std::vector<std::string> touching;                       // 닿은 손가락의 몸들
  };
  mutable std::mutex mutex_;
  std::map<std::string, Seen> seen_;
};

}  // namespace openarm_recycling
