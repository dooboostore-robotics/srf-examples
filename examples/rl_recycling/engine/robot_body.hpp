#pragma once
// 로봇 몸이 바닥을 차지하는 모양 (Nav2 footprint, base_footprint 기준): 로봇 모델 (URDF) 의 충돌 모양 전부 (바퀴 · 접은 팔 · 카메라, 집게는 열림 · 닫힘 둘 다)
//   를 주행 자세 (cruise) 로 놓고 바닥에 비춘 볼록 다각형. 몸 크기가 필요한 곳은 모두 이것을 쓴다 — 숫자를 손으로 적지 않는다
#include <array>
#include <map>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_tf/robot_body.hpp"

namespace rl_recycling {

// 관절 값으로 놓은 링크들 (뿌리 링크 기준). 없는 관절은 0
std::map<std::string, srf_engine::msgs::Transform> link_poses(const srf_engine::UrdfRobot& robot, const std::map<std::string, double>& joints);
// 모양을 감싸는 꼭짓점들 (모양이 놓인 좌표계의 부모 = link_pose 의 좌표계)
std::vector<srf_engine::msgs::Point> shape_corners(const srf_tf::BodyShape& shape, const srf_engine::msgs::Transform& link_pose);
std::vector<srf_engine::msgs::Point> convex_hull(std::vector<srf_engine::msgs::Point> points);  // 바닥 (x, y), 시계 반대
bool inside_footprint(const std::vector<srf_engine::msgs::Point>& footprint, double x, double y);  // 볼록, 시계 반대

// arm: joint1 ~ 4 (주행 자세)
std::vector<srf_engine::msgs::Point> robot_footprint(const srf_engine::UrdfRobot& robot, const std::map<std::string, std::string>& packages,
                                                     const std::array<double, 4>& arm);
// urdf_path 와 configs/poses/manipulator.json 의 cruise 로. 못 구하면 (메시 · 자세가 없다) std::runtime_error — 모르는 몸으로 달리지 않는다
std::vector<srf_engine::msgs::Point> robot_footprint(const srf_engine::Context& context, const std::string& urdf_path);
// 물건을 쥔 몸: 주행 자세 앞으로 나온 물건 (0.167 m, 옆 ±0.045) 까지. 학습 (ml/rl_nav/world/export_world.cpp) 과 같은 두 점이다
std::vector<srf_engine::msgs::Point> carrying_footprint(std::vector<srf_engine::msgs::Point> footprint);
// collision_monitor 의 정지 (몸 앞 6 cm · 옆 1 cm) · 감속 (앞 20 cm · 옆 4 cm) 다각형 [x, y, …]
// 몸을 두른 상자 {x_min, x_max, y_min, y_max} (margin 만큼 넓게): 라이다 · 깊이에 찍힌 제 몸을 거를 때
std::vector<double> body_box(const std::vector<srf_engine::msgs::Point>& footprint, double margin);
// 몸이 앞으로 dx, 이어서 dyaw 만큼 돌면 지금은 안 닿은 칸 (가운데 cells, 몸 기준 · 반 변 half) 에 새로 닿나. 이미 닿은 칸은 안 본다: 벽에 붙은 몸이 떨어져 나올 수 있게
bool touches_more(const std::vector<srf_engine::msgs::Point>& footprint, const std::vector<srf_engine::msgs::Point>& cells, double dx, double dyaw, double half);
// 돌 자리가 없을 때 지금 방향으로 곧게 얼마나 옮기나 (+ 앞, - 뒤, reach 까지): 몸이 칸에 안 닿고 갈 수 있는 곳 중 칸까지 need 넘게 빈 가장 가까운 곳,
//   없으면 가장 많이 빈 곳. 지금도 넉넉하거나 나아질 곳이 없으면 0
double room_shift(const std::vector<srf_engine::msgs::Point>& footprint, const std::vector<srf_engine::msgs::Point>& cells, double reach, double need, double half);
double farthest(const std::vector<srf_engine::msgs::Point>& footprint);  // 바퀴 축에서 가장 먼 꼭짓점 (m): 제자리에서 돌 때 쓰는 둘레
std::vector<double> stop_polygon(const std::vector<srf_engine::msgs::Point>& footprint);
std::vector<double> slow_polygon(const std::vector<srf_engine::msgs::Point>& footprint);
std::string footprint_string(const std::vector<srf_engine::msgs::Point>& footprint);  // Nav2 의 "[[x, y], …]"

}  // namespace rl_recycling
