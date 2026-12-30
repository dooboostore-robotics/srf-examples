#pragma once
// 들어 올린 손끝에 걸린 것이 무엇인가: 시킨 것의 곁을 들었을 수도 있다
#include <optional>
#include <string>
#include <vector>

#include "engine/picking/belt_item.hpp"

namespace openarm_recycling {

class HeldItem {
 public:
  static constexpr double kNear = 0.03;  // m: 손끝에서 물건의 겉까지 이 안이면 쥔 것일 수 있다

  // items: 지금 보이는 것들, asked: 집으라고 한 것 — 손끝에 있으면 먼저다, 아니면 가장 가까운 것
  [[nodiscard]] static std::optional<BeltItem> find(const srf_engine::msgs::Vector3& tip, const std::vector<BeltItem>& items, const std::string& asked);
  [[nodiscard]] static double away(const srf_engine::msgs::Vector3& tip, const BeltItem& item);  // m: 손끝에서 겉까지, 안이면 0
};

}  // namespace openarm_recycling
