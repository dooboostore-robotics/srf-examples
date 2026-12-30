#pragma once
#include <cstdint>
#include <optional>
#include <string>

#include "srf_engine/msgs.hpp"

namespace snake_formation {

// 통제실에 붙은 로봇
struct Robot {
  std::uint64_t id = 0;
  std::string name;
  std::optional<srf_engine::msgs::Pose2D> pose;  // 지도 위 자리. 지도를 아직 모르면 없다
  bool has_map = false;                          // 모두가 쓰는 지도를 받았다
};

}  // namespace snake_formation
