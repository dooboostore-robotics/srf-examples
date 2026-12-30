#pragma once
// 정책이 집을 물건에 대해 아는 것: 관측의 뒷부분. 무엇을 보나 (시뮬레이터의 정답 · 좌표와 손목 카메라) 는 이 뒤에 숨는다
#include <cstddef>
#include <string>
#include <vector>

#include "engine/policy/hand_view.hpp"

namespace openarm_recycling {

class PickSight {
 public:
  virtual ~PickSight() = default;
  // item: 집으라고 한 것, left: 남은 시간 (s). 안 보이면 빈 것. 어느 스레드에서나
  [[nodiscard]] virtual std::vector<float> see(const std::string& item, const HandView& hand, double left) const = 0;
  [[nodiscard]] virtual std::size_t size() const = 0;  // see() 가 주는 수
};

}  // namespace openarm_recycling
