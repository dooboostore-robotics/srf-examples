#pragma once

// 월드마다 걷는 길 (--world): 출발 자세 + 한 바퀴 웨이포인트 (출발 자리로 돌아와 루프가 닫힌다). 360° SLAM 을 보려고 길에 회전을 넣는다:
//   출발에서 천천히 360° (지도가 아직 없다 — 빠른 회전 · 둘러보기는 지도가 생긴 길 중간에), 길 중간에 둘러보기 묶음 (천천히 한 바퀴 · 좌우로 크게 ±100° · 빠르게 한 바퀴),
//   걷다가 180° 돌아 반대로 걷기 (뒤돌아보기), 모퉁이마다 제자리 큰 회전 (Walker 가 방향이 틀리면 돈다), 끝에서 빠르게 360°.
//   회전 속도: 사람 (손에 든 것) 은 빠르게 1.5 rad/s (≈ 86°/s) · 바퀴 로봇은 터틀봇3 한계 1.8 rad/s. 천천히 0.6 rad/s.
//   웨이포인트는 월드 배치 (srf-simulator src/worlds/*.cpp) 를 읽어 벽 · 가구에서 떨어지게 골랐다 — 미로는 벽까지 0.18 m 넘게 (벽이 0.25 m 라 몸이 막히지 않는다, 카메라가 벽을 뚫지 않게).
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "walker.hpp"

namespace walk {

struct WorldRoute {
  srf_engine::msgs::Pose2D start;
  std::vector<Point> route;
  double reach = 0.45;  // Walker 의 웨이포인트 반경
  double speed = 0.6;     // 손 몸의 걷는 빠르기 (m/s, --speed-walk 이 없을 때)
  double tilt_deg = 10.0; // 손 몸의 카메라가 아래로 기운 각 (--tilt-deg 가 없을 때)
};

constexpr double kTau = 6.283185307179586;

// 제자리 회전 묶음: 천천히 한 바퀴 → 좌우로 둘러보기 (+100° · -200° · +100°) → 빠르게 반대로 한 바퀴
inline void add_look_around(std::vector<Point>& route, double x, double y, double fast) {
  route.push_back({x, y, kTau, 0.6});
  route.push_back({x, y, 1.75, fast});
  route.push_back({x, y, -3.5, fast});
  route.push_back({x, y, 1.75, fast});
  route.push_back({x, y, -kTau, fast});
}
inline void add_spin(std::vector<Point>& route, double x, double y, double turn, double rate) { route.push_back({x, y, turn, rate}); }

inline WorldRoute office_world_route(bool wheeled) {
  const double fast = wheeled ? 1.8 : 1.5;
  WorldRoute r{{0.02, 0.02, 0.0}, {}, 0.45};
  add_spin(r.route, 0.3, 0.3, kTau, 0.6);
  for (const auto& p : wheeled ? office_route_wheeled() : office_route()) {
    r.route.push_back(p);
    if (p.x == 17.0 && p.y == 8.0 && r.route.size() < 12) add_look_around(r.route, p.x, p.y, fast);  // 복도 갈림길 (첫 번째) 에서 둘러보기
    if (p.x == 13.0 && p.y == 11.0) {  // 북쪽 긴 복도: 뒤돌아 4 m 되걸었다가 다시 돌아선다
      r.route.push_back({17.0, 11.0});
      r.route.push_back({13.0, 11.0});
    }
  }
  add_spin(r.route, 0.3, 0.3, -kTau, fast);
  return r;
}

// 코워킹 22 × 14 m: 남쪽 벽을 따라 곡선 책상 아래 긴 홀 → 동쪽 통창 (돌망태 · 올리브 나무 · 화분 사이) → 단상 앞 북쪽 띠 (y 9.9, 기둥 줄과 단상 사이) 를 서쪽으로
//   (뒤돌아보기) → 서쪽 벽화 · 유리 칸막이 앞을 남쪽으로 → 출발. 직선 책상 줄 (y 6.8 ~ 7.6) · 기둥 (x 6 · 11 · 16, y 5.5 · 9.0) 은 0.7 m 넘게 비킨다
inline WorldRoute coworking_world_route(bool wheeled) {
  const double fast = wheeled ? 1.8 : 1.5;
  WorldRoute r{{2.5, 2.5, 0.0}, {}, 0.45};
  add_spin(r.route, 2.5, 2.5, kTau, 0.6);
  for (const Point p : {Point{4.5, 0.9}, Point{11.0, 0.9}, Point{16.5, 0.9}}) r.route.push_back(p);
  add_look_around(r.route, 16.5, 0.9, fast);  // 긴 홀 끝에서 둘러보기
  for (const Point p : {Point{17.2, 2.5}, Point{21.1, 2.5}, Point{21.2, 4.6}, Point{20.3, 5.9}, Point{20.3, 9.8}}) r.route.push_back(p);
  add_spin(r.route, 20.3, 9.8, kTau, fast);
  for (const Point p : {Point{16.8, 9.9}, Point{11.0, 9.9}, Point{14.5, 9.9}, Point{11.0, 9.9}, Point{6.5, 9.9}, Point{1.5, 9.9}, Point{1.5, 5.5}, Point{1.6, 3.0}, Point{2.5, 2.5}})
    r.route.push_back(p);
  add_spin(r.route, 2.5, 2.5, -kTau, fast);
  return r;
}

// isaac 미로 (4.48 × 6.37 m, 벽 0.25 m): 가운데 → 북동 → 위 복도 (뒤돌아보기) → 북서 → 가운데 → 서쪽 틈 → 서쪽 긴 길 → 남쪽 → 가운데 틈으로 올라와 닫는다
inline WorldRoute maze_world_route(bool wheeled) {
  const double fast = wheeled ? 1.8 : 1.5;
  WorldRoute r{{0.0, 0.0, 0.0}, {}, 0.2};
  add_spin(r.route, 0.0, 0.0, kTau, 0.6);
  for (const Point p : {Point{0.6, 0.0}, Point{0.6, 1.45}, Point{1.7, 1.45}, Point{1.7, 2.85}, Point{-0.5, 2.85}, Point{0.6, 2.85}, Point{-1.65, 2.85}, Point{-1.65, 1.4},
                        Point{-0.7, 1.4}, Point{-0.7, -0.05}})
    r.route.push_back(p);
  add_look_around(r.route, -0.7, -0.05, fast);  // 가운데 방 서쪽에서 둘러보기
  for (const Point p : {Point{-1.7, -0.05}, Point{-1.7, -2.9}, Point{-1.0, -2.92}, Point{0.0, -2.6}, Point{0.0, -1.5}, Point{0.0, -0.75},
                        Point{0.0, 0.0}})
    r.route.push_back(p);
  add_spin(r.route, 0.0, 0.0, -kTau, fast);
  return r;
}

// 교실 11 × 17 m, 실물 172113 · 171532 의 길 (ICP 가 잰 자리에서 옮겼다, 약 60 m): 사물함 앞에서 출발 → 창가 → 화이트보드 벽을 1 m 옆에 두고 14 m → 스크린 앞 → 서쪽으로 돌아 올라와 → 책상 사이로 가로질러 → 처음 자리.
//   빠르기 0.8 이면 걸음의 가운데값이 0.67 m/s (181941 0.62 · 182236 0.73), 카메라는 아래로 20° (22° · 19°). 정면만 본 171532 는 --tilt-deg 5.
//   먼저 제자리에서 돌지 않는다: 한 바퀴 돌면 방이 다 지도에 들어 실물처럼 틀리지 않는다
inline WorldRoute classroom_world_route(bool wheeled) {
  WorldRoute r{{1.9, 11.0, 0.0}, {}, 0.35, 0.8, 20.0};
  for (const Point p : {Point{1.3, 11.6}, Point{1.3, 15.9}, Point{9.9, 15.9}, Point{9.9, 1.7}, Point{1.3, 1.7}, Point{1.3, 7.3}, Point{8.7, 7.3}, Point{8.7, 11.0}, Point{1.9, 11.0}}) r.route.push_back(p);
  add_spin(r.route, 1.9, 11.0, -0.5 * kTau, wheeled ? 1.8 : 0.9);  // 처음 보던 쪽 (동쪽) 으로
  return r;
}

inline bool world_route(const std::string& world, bool wheeled, WorldRoute& out) {
  if (world == "office") out = office_world_route(wheeled);
  else if (world == "coworking") out = coworking_world_route(wheeled);
  else if (world == "maze") out = maze_world_route(wheeled);
  else if (world == "classroom") out = classroom_world_route(wheeled);
  else return false;
  return true;
}

}  // namespace walk
