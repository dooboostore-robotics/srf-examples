#pragma once
// RTS 모으기: 여러 로봇에게 한 점을 찍으면 대형을 지키지 않고 그 점 둘레에 살짝 떨어져 모인다 (RTS 게임처럼).
//   자리 = 찍은 점을 가운데로 kSpacing 간격 육각 격자 칸. 칸은
//     - 지도 (있으면) 에서 반경 kClear 안이 모두 빈 칸
//     - 모이지 않는 다른 로봇에서 kSpacing 넘게 떨어져 있다
//   찍은 점에서 길 거리 (지도 위 다익스트라 — 벽 너머 칸은 길로 멀다) 가 짧은 칸부터 고른다. 못 가는 칸은 뺀다.
//   가까운 칸 N 개 (로봇이 6 대 이하면 N + 2 개) 에서 골라 나눈다: 먼저 선 로봇이 좁은 곳에 서서 뒤 로봇 길을 막는 일이 적게, 다음 로봇 → 칸 길 거리 제곱의 합이 가장 작게
//   (로봇이 적으면 모두 따져 본다 — 길이 서로 덜 엇갈린다).
//   방향: yaw 를 주면 모두 그 방향, 안 주면 로봇마다 오는 방향 (이미 칸 위면 지금 방향).
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace multi_control::gather {

// 칸 사이 (m): 터틀봇은 제자리에서 돌 때 반경 0.238 m (몸 모서리) 원을 쓴다 — 0.5 m 로 시험하니 도착 뒤 끝 방향으로 돌다 옆 로봇에 닿는다고 RPP 가 멈췄다.
//   0.6 = 0.238 × 2 + 따라가기 여유 (avoid_node.cpp, 0.02 × 2) + 0.08 (Claude 제안값). 같은 방향이면 몸 사이가 0.33 m 빈다
constexpr double kSpacing = 0.6;
// 칸 가운데에서 이 반경 (m) 안이 빈 칸이어야: 몸 모서리 0.238 m + 0.11 (Claude 제안값). 0.25 로 시험하니 벽 사이 0.68 m 통로 안 칸을 골라
//   그 칸으로 가는 로봇이 벽 끝을 돌다 멈췄고 뒤 로봇 길도 막았다 — 통로 · 벽 끝이 아닌 넓은 곳에 서게
constexpr double kClear = 0.35;
constexpr int kRings = 8;         // 찍은 점에서 고리 몇 겹까지 (8 × 0.6 = 4.8 m)

struct Mover {
  std::string tag;
  double x = 0.0, y = 0.0, yaw = 0.0;  // 지금 자리 (경유지면 줄의 마지막 점)
};
struct Slot {
  double x = 0.0, y = 0.0, yaw = 0.0;
};

// 로봇 꼬리표 → 자리. 자리를 못 받은 로봇은 빠진다 (칸이 모자람). map 이 없으면 지도 검사를 건너뛴다
std::map<std::string, Slot> plan(const std::vector<Mover>& movers, double x, double y, std::optional<double> yaw,
                                 const srf_engine::msgs::OccupancyGrid* map, const std::vector<std::pair<double, double>>& others);

}  // namespace multi_control::gather
