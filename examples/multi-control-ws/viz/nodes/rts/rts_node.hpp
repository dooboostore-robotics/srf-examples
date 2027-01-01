#pragma once
// RTS 조작 (viz 중앙 서버의 노드 — front/RtsPlugin.ts 가 부른다): 화면에서 고른 로봇들에게 navigate_to_pose 를 보내고, 경유지를 로봇마다 줄 세워 하나씩 보낸다.
//   - go: 로봇 꼬리표 "이름#id" 마다 자세 목록. append = false 면 줄을 버리고 새로 (bt_navigator 가 앞 목표를 새 목표로 바꾼다), true 면 줄 뒤에 붙인다.
//   - gather: 여러 로봇이 찍은 점 둘레에 살짝 떨어져 모인다 (gather.hpp — 지도 빈 칸 · 다른 로봇을 피한 0.6 m 칸). 자리를 정해 go 로 보낸다.
//   - stop: 그 로봇들의 주행 목표를 누가 보냈든 거두고 줄을 비운다 (미션이 모는 로봇은 거절). stop_all: 이 노드가 보낸 모든 로봇.
//   - 교통 관제 (traffic, 미션이 없으면 nullptr) 가 모는 로봇에는 보내지 않는다. 교통 관제는 실패 · 취소된 구간을 1 초 뒤 다시 보내므로 둘이 서로 목표를 뺏는다.
//     RTS 로 가던 로봇을 미션이 잡으면 RTS 줄을 버린다 (미션이 먼저).
//   - 보낸 로봇은 교통 관제에서 그래프 밖으로 빼고 (leave), 마지막 목표가 정점에서 kSettle 안이면 그 정점에 다시 세운다 (settle).
//   걸음은 자기 스레드 (5 Hz): 목표에 닿으면 줄의 다음 것을 보낸다. 실패하면 줄을 비우고 까닭을 남긴다 (다시 보내지 않는다 — 사람이 다시 찍는다).
#include <atomic>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_nav/msgs.hpp"
#include "nodes/rts/gather.hpp"

namespace multi_control {
class TrafficSchedulerNode;
}

namespace multi_control {

class RtsNode final : public srf_engine::Node {
 public:
  struct Pose {
    double x = 0.0, y = 0.0, yaw = 0.0;  // 지도 (map) 좌표
  };
  RtsNode(srf_engine::Context& context, TrafficSchedulerNode* traffic);
  ~RtsNode() override;

  // 로봇 꼬리표마다 자세들을 보낸다. 못 보낸 로봇 → 까닭
  std::map<std::string, std::string> go(const std::map<std::string, std::vector<Pose>>& goals, bool append);
  // 모으기: movers 가 (x, y) 둘레에 모인다 (yaw 없으면 오는 방향). placed = 정한 자리. 못 보낸 로봇 → 까닭
  std::map<std::string, std::string> gather(const std::vector<gather::Mover>& movers, double x, double y, std::optional<double> yaw, bool append,
                                            std::map<std::string, Pose>& placed);
  // 돌려주는 것 = 멈추라는 말이 안 닿은 로봇의 꼬리표 ("a, b"). 끊긴 로봇이다: 다시 붙으면 걸음이 취소한다
  std::string stop(const std::vector<std::string>& robots);
  std::string stop_all();
  [[nodiscard]] bool has_map(const std::vector<gather::Mover>& movers) const;  // 모이는 로봇의 map 을 받았다 (없으면 모으기가 벽을 못 본다)
  [[nodiscard]] srf_engine::Json status() const;  // 꼬리표마다 state (going · done · failed · stopped · unstopped · taken) · why · 남은 줄

 private:
  using Nav = srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult>;
  using Handle = srf_engine::ClientGoalHandle<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult>;
  struct Robot {
    std::deque<Pose> queue;  // 남은 경유지 (맨 앞 = 지금 가는 곳)
    std::shared_ptr<Handle> handle;
    bool unsure = false;     // 손잡이는 없는데 로봇이 목표를 하고 있을 수 있다: 보냈는데 답이 없었거나, 하던 중에 끊겼다
    bool stopping = false;   // 멈추라는 말이 아직 안 닿았다
    std::string state, why;
  };
  void loop();
  void step();
  bool send_front(const std::string& tag, Robot& robot);
  bool cancel(const std::string& tag, Robot& robot);  // 거두고 줄을 비운다. 안 닿았으면 false

  [[nodiscard]] bool busy(const std::string& tag) const;  // 미션이 이 로봇을 모는 중

  TrafficSchedulerNode* traffic_;
  Nav nav_;
  mutable std::mutex mutex_;
  std::map<std::string, Robot> robots_;
  // 로봇의 map_server 가 내는 map — 낸 App id 마다 마지막 것 (Fleet 공유 지도면 모두 같다)
  [[nodiscard]] std::shared_ptr<const srf_engine::msgs::OccupancyGrid> map_of(const std::vector<gather::Mover>& movers) const;
  mutable std::mutex map_mutex_;
  std::map<std::uint64_t, std::shared_ptr<const srf_engine::msgs::OccupancyGrid>> maps_;
  srf_engine::Subscription<srf_engine::msgs::OccupancyGrid> map_sub_;
  // 로봇 이름 → 마지막 자리 (로봇이 내는 tf). 모을 때 모이지 않는 로봇 자리를 비운다.
  //   shortcut: 모든 로봇이 같은 지도 (Fleet 의 공유 지도) 위에 있다고 본다. map → odom 이 아직 없으면 odom 을 지도로 본다
  struct Place {
    Pose map_odom, odom_base;
    bool known = false;  // odom → base_footprint 를 받았다
  };
  void on_tf(const srf_engine::msgs::TFMessage& message);
  std::mutex place_mutex_;
  std::map<std::string, Place> places_;
  srf_engine::Subscription<srf_engine::msgs::TFMessage> tf_sub_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace multi_control
