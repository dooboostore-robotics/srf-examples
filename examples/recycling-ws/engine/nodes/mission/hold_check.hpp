#pragma once

// 쥐고 있나: 그리퍼 전류 + 벌림. 미션 (MissionManagerNode::holding) 이 쓰는 계산만 — 노드 없이 시험한다.
//   그리퍼마다 다른 값 (열림 · 닫힘 · 끝까지 닫힘 · 멈춤 판단) 은 모두 정책 pick.* 에서 온다 — 여기에 그리퍼를 정해 두지 않는다
#include <cmath>
#include <limits>
#include <optional>

#include "nodes/mission/mission_policy.hpp"

namespace srf_recycling_ws {

struct GripState {
  double position = 0.0;                                         // 그리퍼 관절 값 (pick.grip_open · grip_closed 와 같은 단위)
  double current = std::numeric_limits<double>::quiet_NaN();  // 그리퍼 모터 전류 (A) — 모르면 NaN
  double command = std::numeric_limits<double>::quiet_NaN();  // 마지막 그리퍼 목표 (같은 단위) — 모르면 NaN (VLA 가 쥐었다 · "그대로")
  double still_s = 0.0;                                          // 멈춘 지 (초)
};

// 전류가 hold_current_a 이상이면 쥐었다. 낮거나 모르면 벌림으로: 끝까지 닫으라 했는데 덜 닫힌 채 hold_still_s 동안 멈췄으면 사이에 무엇이 있다.
//   부드럽게 눌리는 것은 쥐고 있어도 전류가 기준 아래로 내려간다. 떨어뜨리면 손가락이 끝까지 닫힌다 (empty_grip 아래).
//   열린 손 · 닫히는 중 · 목표를 모를 때는 벌림을 쓰지 않는다 — 열린 손 앞 물체를 쥔 것으로 보지 않게. nullopt = 모른다
inline std::optional<bool> is_holding(const GripState& g, const MissionPolicy::Pick& k) {
  const bool known = !std::isnan(g.current);
  if (known && g.current >= k.hold_current_a) return true;
  if (g.position < k.empty_grip) return known ? std::optional<bool>(false) : std::nullopt;  // 끝까지 닫혔다 — 전류를 모르면 얇은 것일 수도
  if (std::isnan(g.command)) return !known;
  if (g.command >= k.empty_grip || g.position > k.grip_open - k.hold_open_margin) return false;  // 닫으라 한 적이 없거나 아직 열려 있다
  if (g.still_s >= k.hold_still_s) return true;
  return known ? std::optional<bool>(false) : std::nullopt;  // 닫히는 중
}

}  // namespace srf_recycling_ws
