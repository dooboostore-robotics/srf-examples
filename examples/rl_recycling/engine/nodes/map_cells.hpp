#pragma once

// 2D 지도 (OccupancyGrid) 칸 묻기 — 로봇 미션과 PC 의 object-detector 가 같이 쓴다 (한 곳에만 둔다).
#include <cmath>
#include <cstddef>

#include "srf_engine/msgs.hpp"

namespace rl_recycling::map_cells {

// (x, y) 가 빈 칸인가. 지도가 없으면 거르지 않는다 (true), 지도 밖은 false.
//   가운데 칸이 빈 칸이어야 한다 — 벽 칸에 겹친 것은 버린다 (예전엔 옆 칸만 비어도 통과해 벽 속 · 벽 너머 마커가 남았다)
inline bool on_floor(const srf_engine::msgs::OccupancyGrid& map, double x, double y) {
  const auto& info = map.info;
  if (info.resolution <= 0.0 || info.width == 0 || info.height == 0) return true;
  const int u = static_cast<int>(std::floor((x - info.origin.position.x) / info.resolution));
  const int v = static_cast<int>(std::floor((y - info.origin.position.y) / info.resolution));
  if (u < 0 || v < 0 || u >= static_cast<int>(info.width) || v >= static_cast<int>(info.height)) return false;
  const auto value = map.data[static_cast<std::size_t>(v) * info.width + static_cast<std::size_t>(u)];
  return value >= 0 && value < 50;
}

// (x, y) 둘레 margin_m 안에 막힌 칸 · 모르는 칸 · 지도 밖이 있나. 지도가 없으면 false
inline bool near_blocked(const srf_engine::msgs::OccupancyGrid& map, double x, double y, double margin_m) {
  const auto& info = map.info;
  if (info.resolution <= 0.0 || info.width == 0 || info.height == 0) return false;
  const int reach = static_cast<int>(std::ceil(margin_m / info.resolution));
  const int u0 = static_cast<int>(std::floor((x - info.origin.position.x) / info.resolution));
  const int v0 = static_cast<int>(std::floor((y - info.origin.position.y) / info.resolution));
  for (int dv = -reach; dv <= reach; ++dv)
    for (int du = -reach; du <= reach; ++du) {
      const int u = u0 + du, v = v0 + dv;
      if (u < 0 || v < 0 || u >= static_cast<int>(info.width) || v >= static_cast<int>(info.height)) return true;
      const auto value = map.data[static_cast<std::size_t>(v) * info.width + static_cast<std::size_t>(u)];
      if (value < 0 || value >= 50) return true;
    }
  return false;
}

}  // namespace rl_recycling::map_cells
