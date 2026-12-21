// 쥐고 있나 (hold_check.hpp): 전류 · 벌림. 벌림 값은 기본 정책 (pick.*) 의 그리퍼에서 잰 것 — 다른 그리퍼는 정책 값만 바꾼다
#include "nodes/mission/hold_check.hpp"
#include "test_framework.hpp"

#include <limits>
#include <optional>

namespace {

using srf_recycling_ws::GripState;
using srf_recycling_ws::is_holding;

constexpr double kUnknown = std::numeric_limits<double>::quiet_NaN();
const srf_recycling_ws::MissionPolicy::Pick kPick{};

}  // namespace

SRF_TEST(hold_check_current_is_enough) {
  CHECK(is_holding({0.005, 0.35, kPick.grip_closed, 0.0}, kPick) == std::optional<bool>(true));
  CHECK(is_holding({-0.0098, 0.35, kPick.grip_closed, 2.0}, kPick) == std::optional<bool>(true));  // 얇은 것
}

SRF_TEST(hold_check_low_current_but_kept_open_by_the_item) {
  // 쥔 물체 폭 30 mm ~ 57 mm 에서 그리퍼가 멈춘 자리
  for (const double position : {-0.0060, -0.0041, 0.0046, 0.0069}) {
    CHECK(is_holding({position, 0.05, kPick.grip_closed, 1.0}, kPick) == std::optional<bool>(true));
    CHECK(is_holding({position, kUnknown, kPick.grip_closed, 1.0}, kPick) == std::optional<bool>(true));
  }
}

SRF_TEST(hold_check_empty_hand_closes_fully) {
  CHECK(is_holding({-0.0098, 0.05, kPick.grip_closed, 1.0}, kPick) == std::optional<bool>(false));
  CHECK(is_holding({-0.0098, kUnknown, kPick.grip_closed, 1.0}, kPick) == std::nullopt);  // 전류를 모른다 → 눈으로 본다
}

SRF_TEST(hold_check_takes_its_limits_from_the_policy) {
  // 다른 그리퍼: 단위 · 열림 · 닫힘 · 멈춤 판단이 모두 정책에서 온다 (여기서는 벌림 0 ~ 1, 닫힘 0)
  srf_recycling_ws::MissionPolicy::Pick other = kPick;
  other.grip_open = 1.0, other.grip_closed = 0.0, other.empty_grip = 0.05, other.hold_open_margin = 0.1, other.hold_still_s = 2.0;
  CHECK(is_holding({0.4, 0.05, other.grip_closed, 2.5}, other) == std::optional<bool>(true));
  CHECK(is_holding({0.4, 0.05, other.grip_closed, 1.0}, other) == std::optional<bool>(false));  // 아직 hold_still_s 전
  CHECK(is_holding({0.95, 0.05, other.grip_closed, 5.0}, other) == std::optional<bool>(false));  // 열림에서 margin 안
  CHECK(is_holding({0.02, 0.05, other.grip_closed, 5.0}, other) == std::optional<bool>(false));  // 끝까지 닫혔다
}

SRF_TEST(hold_check_ignores_the_opening_unless_told_to_close) {
  CHECK(is_holding({0.0175, 0.05, kPick.grip_open, 5.0}, kPick) == std::optional<bool>(false));    // 열린 손
  CHECK(is_holding({0.0170, 0.05, kPick.grip_closed, 5.0}, kPick) == std::optional<bool>(false));  // 닫기가 안 먹었다
  CHECK(is_holding({0.0050, 0.05, kPick.grip_closed, 0.2}, kPick) == std::optional<bool>(false));  // 닫히는 중
  CHECK(is_holding({0.0050, kUnknown, kPick.grip_closed, 0.2}, kPick) == std::nullopt);
  CHECK(is_holding({0.0050, 0.05, kUnknown, 5.0}, kPick) == std::optional<bool>(false));  // VLA 가 쥐는 중 · "그대로": 전류로만
}
