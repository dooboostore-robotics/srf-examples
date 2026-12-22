#pragma once
// 로봇끼리 피하기 (viz 중앙 서버의 노드): 로봇마다 "다른 로봇들의 몸 자리" 를 점구름 (map 좌표) 으로 그 로봇에게만 보낸다.
//   로봇의 global costmap (토픽 fleet_obstacles — 몸을 더 크게) · local costmap (fleet_obstacles_local) 이 장애물 층 (voxel_layer) 으로 넣는다 (engine/engine.cpp) — planner 가 1 초마다 다시 찾을 때
//   서 있는 로봇이든 가는 로봇이든 돌아가고, RPP 는 앞 경로에 로봇이 들어오면 선다.
//   왜 라이다가 아니라 관제인가: 시뮬 라이다는 다른 로봇을 못 본다 (srf-simulator 의 광선은 벽 · 물체 그룹만 맞힌다).
//     실기 라이다는 보지만 이 ws 의 costmap 은 라이다 장애물 층을 안 쓴다 (collision_monitor 만 — engine.cpp 의 local costmap 설명).
//   자리 = 로봇이 내는 tf (map → odom, odom → base_footprint) 를 보낸 App 마다 따로 모아 잇는다 (로봇 이름으로 — 다시 켜져 App 이 바뀌어도 이어진다).
//   연결이 끊긴 로봇은 마지막 자리에 서 있는 것으로 둔다 (그 자리에 멈춰 있다). forget = 사람이 치웠다 (Fleet 의 [치움]) — 다시 tf 가 오면 다시 넣는다.
//   shortcut: 모든 로봇이 같은 지도 (Fleet 의 공유 지도) 위에 있다고 본다 — 지도가 다르면 map 좌표가 다른 곳이다 (RTS 와 같은 전제).
#include <chrono>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>

#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"

namespace multi_control {

class AvoidNode final : public srf_engine::Node {
 public:
  struct Pose {
    double x = 0.0, y = 0.0, yaw = 0.0;  // 지도 (map) 좌표, base_footprint
  };
  explicit AvoidNode(srf_engine::Context& context);

  [[nodiscard]] std::map<std::string, Pose> poses() const;  // 로봇 이름 → 마지막 자리 (끊긴 로봇 포함, 치운 로봇 제외)
  [[nodiscard]] std::optional<Pose> pose(const std::string& robot) const;
  void forget(const std::string& robot);  // 사람이 치웠다: 다른 로봇의 장애물에서 뺀다 (다시 tf 가 오면 다시 넣는다)
  [[nodiscard]] srf_engine::Json status() const;  // 이름 → { x, y, age (초) }

 private:
  struct Tf {
    double x = 0.0, y = 0.0, yaw = 0.0;
    bool have = false;
  };
  struct Robot {
    std::uint64_t app = 0;  // 마지막으로 tf 를 보낸 App
    Tf map_odom, odom_base;
    std::chrono::steady_clock::time_point heard;
  };
  void on_tf(const srf_engine::msgs::TFMessage& message);
  void publish_all();
  [[nodiscard]] static std::optional<Pose> pose_of(const Robot& robot);

  mutable std::mutex mutex_;
  std::map<std::string, Robot> robots_;
  srf_engine::Subscription<srf_engine::msgs::TFMessage> tf_sub_;
  srf_engine::Timer timer_;
};

}  // namespace multi_control
