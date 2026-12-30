#pragma once
// 물건 하나를 집는 길과 그 때
#include "engine/picking/belt_item.hpp"
#include "engine/picking/meeting.hpp"
#include "engine/picking/motion.hpp"

namespace openarm_recycling {

struct Pick {
  BeltItem item;
  double start = 0.0;     // s: approach 를 보낼 때 (App 의 시계)
  Motion approach;        // 물건 위로 가서 함께 간다
  double grasp_at = 0.0;  // s: grasp 를 보낼 때
  Motion grasp;           // 내려가고, 따라가며 닫고, 든다
  double close_at = 0.0;  // s: 손가락을 닫기 시작할 때
  Meeting meeting;
};

}  // namespace openarm_recycling
