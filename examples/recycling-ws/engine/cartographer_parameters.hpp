#pragma once
// cartographer 파라미터 (카메라 · 라이다 SLAM): 로봇 엔진과 PC 의 cartographer 패키지 (recycling-ws/cartographer) 가 같이 쓴다 — 값이 두 군데서 따로 놀지 않게
#include <map>
#include <numbers>
#include <string>

#include "srf_engine/node.hpp"

namespace srf_recycling_ws {

struct CartographerSetup {
  std::string mode = "idle";         // mapping · localization · idle
  bool lidar = false;                // 라이다 스캔도 쓴다
  std::string scan_topic = "scan";
  std::string points_topic;          // 카메라 점 구름 (빈 것 = 안 씀)
  std::string visual_topic = "off";  // 영상 움직임 (visual odometry) 구름, "off" = 끔
  bool map_surface = false;          // 받은 구름을 쌓아 map_surface (3D 지도) 로 낸다
};

inline std::map<std::string, srf_engine::ParamValue> cartographer_parameters(const CartographerSetup& s) {
  return std::map<std::string, srf_engine::ParamValue>{
            {"mode", s.mode},
            // 3D 지도: 카메라 SLAM 이면 cartographer 가 받은 구름을 쌓아 map_surface 로 낸다 → 지도 저장 때 surface.ply · 불러올 때 map_surface_loaded
            //   → global costmap 의 3D 층 (사용자 2026-12-18: 포인트클라우드가 있으면 costmap 도 3D). 재구성 노드를 켰으면 그쪽이 낸다 (둘이 같은 토픽에 내지 않게)
            {"map_surface_topic", std::string(s.map_surface ? "map_surface" : "")},
            // SLAM 이 카메라를 쓰면 (slam_camera_) 카메라가 낸 색 점 구름을 그대로 받는다 (재구성 노드를 거치지 않는다). 자기 몸은 points_min_range 로 뺀다:
            //   손목 카메라 앞에는 그리퍼뿐이고 깊이 최소 거리 (0.28 m) 안쪽이라 점이 거의 안 생긴다. 다른 토픽으로 바꾸려면 SRF_RECYCLING_WS_POINTS_TOPIC
            {"points_min_range", 0.3},
            {"points_max_range", 3.0},  // D435 는 먼 곳 · 유리 · 반사 바닥에서 튄다: 벽 너머까지 빈칸 줄무늬가 그려졌다 (실기 2026-12-18)
            //   자기 몸 (팔 · 그리퍼 · 몸통) 은 URDF 충돌 모양으로 뺀다 — 재구성 노드가 하던 것 (같은 코드: srf_tf/robot_body.hpp)
            {"points_self_filter_padding", 0.02},  // package:// 메시는 App 의 context.packages() (--config 의 packages) 로 찾는다
            //   자기 몸은 TF 프레임에 붙인 상자로 뺀다 (재구성 노드의 자기 몸 거르기 대신): 그리퍼 (손끝 둘레) · 몸통. 실행 중에 viz 의 파라미터로 고치거나 더할 수 있다
            {"points_exclude_boxes", std::string("end_effector_link:0,0,0,0.20,0.16,0.10;base_link:0,0,0.13,0.40,0.36,0.22")},  // 몸통 상자의 밑은 바닥 위 (바닥까지 덮으면 발밑 바닥이 빠진다)
            {"scan_topic", s.lidar ? s.scan_topic : std::string()},
            {"points_topic", s.points_topic},
            // 실기: 팔 끝 카메라 자세 오차로 바닥이 2 m 에서 ~8 cm 뜬다 — 먼 바닥이 벽으로 찍힌다 (2026-12-17 실기 지도가 검게 찼다) → 1 m 마다 3 cm 씩 바닥 여유 (2 m 에서 11 cm; slam_trial 2026-12-17: 0 · 0.03 · 0.05 가 한 번씩 돌린 값으로는 가리기 어렵다 — 0.05 는 낮은 벽을 놓쳐 덮는 넓이가 준다).
            //   높이를 통째로 0.15 로 올리면 낮은 벽 (시뮬 방) 이 안 보여 카메라만으로는 시작을 못 한다
            {"points_floor_slope", 0.03},
            //   카메라만: 도는 동안 odom 이 틀리면 좁은 시야의 매칭이 못 바로잡는다 → 카메라의 색 점 구름에서 움직임을 직접 구한다 (srf-cartographer visual_odometry).
            //   끄기 · 견주기: SRF_RECYCLING_WS_VISUAL_TOPIC=off
            {"visual_topic", s.visual_topic == "off" ? std::string() : s.visual_topic},
            //   카메라는 발밑 (앞 ~0.4 m) 을 못 봐서 지나온 길이 모름으로 남는다 — 몸 자리 (반경 0.15 m, 몸보다 작게) 는 빈 칸으로
            {"body_clear_radius", s.lidar ? 0.0 : 0.15},
            //   wall_yaw_lock (벽 방향으로 방향 잡기) 은 꺼 둔다: 방 크기 시뮬 (examples/points-map-surface sim_check --drift --spins) 에서 켜나 끄나 선 뒤 오차 0.0 ~ 0.7° 로 같았다.
            //   실기에서 돌 때 틀어지면 viz 의 파라미터로 켜 본다 (도는 중 바퀴 · 자이로가 시뮬보다 나쁠 때 듣는다)
            {"match_every", std::int64_t{1}},
            {"num_matching_points", std::int64_t{40}},
            //   카메라만: 좁은 시야 (70°) 의 벽 한 조각은 넓은 창 안 어디에나 맞는다 — 창을 좁힌다 (실기 2026-12-17: 0.25 m · 15° 로 map→odom 이 1.27 m · 18° 미끄러졌다)
            {"linear_search_window", s.lidar ? 0.25 : 0.1},
            {"angular_search_window", (s.lidar ? 15.0 : 6.0) * std::numbers::pi / 180.0},
            // 예상 위치에서 벗어난 만큼 점수를 깎는다. odom이 정확한데도 스캔 매칭이
            // 사람/물품에 끌려 map→odom을 끌고 가지 않게 강하게 둔다 (1.0 → 4.0).
            //   카메라만: 시야가 좁아 벽 한 면만 보일 때 매칭이 벽을 따라 미끄러진다 → 50 (examples/points-map-surface 의 sim_check --drift: 0 → 1.56 m · 50 → 0.05 m)
            {"matcher.translation_delta_cost_weight", s.lidar ? 4.0 : 50.0},
            {"matcher.rotation_delta_cost_weight", s.lidar ? 4.0 : 50.0},
            {"map_publish_period_sec", 2.0},
            {"tf_publish_period_sec", 0.02},
            {"tf_smoothing", 0.35}};
}

}  // namespace srf_recycling_ws
