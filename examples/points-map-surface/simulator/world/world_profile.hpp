#pragma once
// 월드마다 이 앱이 다르게 하는 것 (월드 파일의 이름으로 고른다. 모르는 이름이면 기본값): --robots 로 넣은 드론의 높이 · 3D 지도 칸 · 진실 화면의 처음 시야 · 마을 여부 (마을에서는 드론이 지붕 · 빌딩 벽만 2D 지도로 본다).
//   월드의 모양과 로봇은 월드 파일에 있다 (configs/simulator/worlds).
#include <string>

namespace points_map_surface::sim {

struct WorldProfile {
  std::string name;           // 월드 파일의 이름 (room · town · arena …)
  double drone_altitude = 0.3;  // 드론이 떠서 지키는 높이 (m)
  double voxel = 0.02;          // 3D 지도의 칸 (m) — 넓은 월드는 크게 (map_surface 메시지 하나가 4 MiB 를 넘지 않게)
  double view_distance = 0.0;   // 진실 화면이 처음 보여 주는 거리 (0 = 화면 기본값)
  bool town = false;            // 마을: 드론 높이에서는 바닥을 빼고 집 · 빌딩 벽이 2D 지도가 된다
};

inline WorldProfile world_profile(const std::string& name) {
  if (name == "town") return WorldProfile{"town", 1.0, 0.05, 9.0, true};
  if (name == "arena") return WorldProfile{"arena", 0.3, 0.02, 5.5, false};
  return WorldProfile{name};
}

}  // namespace points_map_surface::sim
