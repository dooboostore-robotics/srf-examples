#pragma once
// 고른 월드의 설정 (시뮬레이터의 --world): 드론 높이 · 3D 지도 칸 · 진실 화면의 처음 시야 · 마을 여부 (마을에서는 드론이 지붕 · 빌딩 벽만 2D 지도로 본다).
//   월드의 모양은 srf-simulator 가 준다 (data/worlds 의 brick-room · town · arena).
#include <optional>
#include <string>

namespace points_map_surface::sim {

struct WorldProfile {
  std::string name;           // room · town · arena
  double drone_altitude = 0.3;  // 드론이 떠서 지키는 높이 (m)
  double voxel = 0.02;          // 3D 지도의 칸 (m) — 넓은 월드는 크게 (map_surface 메시지 하나가 4 MiB 를 넘지 않게)
  double view_distance = 0.0;   // 진실 화면이 처음 보여 주는 거리 (0 = 화면 기본값)
  bool town = false;            // 마을: 드론 높이에서는 바닥을 빼고 집 · 빌딩 벽이 2D 지도가 된다
};

// room · town · arena 중 하나. 모르는 이름이면 비운다
inline std::optional<WorldProfile> find_world_profile(const std::string& name) {
  if (name == "room") return WorldProfile{"room", 0.3, 0.02, 0.0, false};
  if (name == "town") return WorldProfile{"town", 1.0, 0.05, 9.0, true};
  if (name == "arena") return WorldProfile{"arena", 0.3, 0.02, 5.5, false};
  return std::nullopt;
}

}  // namespace points_map_surface::sim
