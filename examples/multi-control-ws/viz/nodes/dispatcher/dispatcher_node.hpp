#pragma once
// 배차 (viz 중앙 서버의 노드 — Open-RMF 의 작업 배정 자리). viz App 의 파일 (<artifacts>/viz — 시뮬레이션은 artifacts/viz) 을 쓴다:
//   maps/<지도>/  공유 지도 — 로봇이 붙으면 그 로봇의 map_catalog 에 파일을 넣고 (put_map_file) 불러오게 한다 (load_map: 지도 · localization ·
//                 시작 자세 = 그 로봇의 출발점 — markers.yaml 의 start 마커를 로봇마다 만들어 넣는다). 로봇은 SLAM 없이 같은 지도 위에서 자기 자리를 안다
//   fleet/mission.json · graph.yaml  미션 (lessons 21): run(policy, handoff) 이 계획을 세우고, 주문마다 보내는 시각이 되면 교통 관제 (TrafficSchedulerNode) 에 넘긴다.
//                 도착 시각을 재고, 끝나면 runs/<시각>/result.json 에 계획 · 실제 · 마지막 완료 시간을 남긴다
//   미션 중에 로봇이 끊기면 미션은 멈추지 않는다: 그 로봇이 아직 닿지 않은 주문을 다른 로봇에게 넘긴다 (hand_over).
//                 받을 로봇 = 서 있고 맡은 주문이 없는 로봇 중 목적지까지 가장 가까운 것. 끊긴 로봇이 막은 길 (교통 관제 hold) 로 가야 하면 빼고,
//                 받을 로봇이 없으면 기다린다 (하나가 주문을 마치거나, 끊긴 로봇이 다시 붙어 그 자리에서 자기 주문을 이어갈 때까지).
//                 주문을 넘긴 뒤 다시 붙은 로봇은 서면 출발점으로 돌려보낸다 (순환로 정점에 서 있으면 다른 로봇을 막는다)
//   걸음은 자기 스레드 (2 Hz) — 로봇에 보내는 서비스 호출 (지도 파일 · 불러오기) 이 viz 의 다른 일을 막지 않게.
#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "nodes/fleet/fleet.hpp"
#include "nodes/avoid/avoid_node.hpp"
#include "nodes/traffic_scheduler/traffic_scheduler_node.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"

namespace multi_control {

class DispatcherNode final : public srf_engine::Node {
 public:
  // avoid: 로봇이 내는 실제 자리 (없으면 nullptr) — 미션을 시작할 때 출발점에 정말 서 있는지 본다 (관제가 여럿이면 다른 관제가 옮겼을 수 있다).
  //   치움 (clear_lost) 이 끊긴 로봇을 다른 로봇의 장애물에서도 뺀다
  DispatcherNode(srf_engine::Context& context, TrafficSchedulerNode& traffic, fleet::Mission mission, std::string artifacts, AvoidNode* avoid = nullptr);
  ~DispatcherNode() override;

  [[nodiscard]] fleet::Plan plan(const std::string& policy, double handoff) const;
  [[nodiscard]] fleet::Mission present_mission() const;
  std::string go_home();  // 빈 문자열 = 보냈다, 아니면 이유
  // 미션을 시작한다 (모든 로봇이 준비 · 서 있을 때만). 못 하면 까닭을 돌려준다 (빈 문자열 = 시작)
  std::string run(const std::string& policy, double handoff);
  void stop();  // 남은 주문을 버리고 주행을 멈춘다
  void reset_robot(const std::string& name);  // 지도 배포부터 다시
  // 치움 (자리 풀기): 사람이 연결 끊긴 로봇을 경기장에서 치웠다. 교통 관제가 막아 둔 자리 (정점 · 차선 · 공용 구간) 와 피하기 장애물을 풀어
  //   다른 로봇이 지나가게 하고, 맡은 주문은 넘기기 (hand_over) 가 다른 로봇에게 준다. 다시 붙으면 새로 켜진 것처럼 지도를 넣고 출발점에 둔다.
  //   끊긴 로봇만 받는다. 못 하면 까닭 (빈 문자열 = 풀었다)
  std::string clear_lost(const std::string& name);
  [[nodiscard]] srf_engine::Json status() const;

 private:
  struct Robot {
    fleet::MissionRobot spec;
    std::string state = "waiting";  // waiting (안 붙음) → map (지도 넣는 중) → ready (지도 위 · 출발점) · error
    std::string detail;
    double next_try = 0.0;
    bool lost = false;  // 붙어 있다가 끊겼다 (다시 붙으면 지운다) — 관제 화면이 붉은 테두리로 보인다
    bool cleared = false;  // 끊긴 뒤 사람이 치웠다 (clear_lost) — 다시 붙으면 지운다
    std::uint64_t app = 0;  // 지도를 넣은 App (id). 같은 App 이 다시 붙으면 연결만 끊겼던 것 — 지도 · 위치가 로봇에 그대로다
  };
  struct Handed {  // 넘긴 주문
    std::string from, to;  // 끊긴 로봇 → 받은 로봇
    double at = 0.0;       // 넘긴 시각 (시작부터 초)
  };
  struct Run {
    fleet::Plan plan;  // 주문을 넘기면 jobs 의 robot 을 받은 로봇으로 바꾼다
    double start = 0.0;                    // 벽시계 (초)
    std::map<std::string, double> sent;    // 주문 → 보낸 시각 (시작부터 초)
    std::map<std::string, double> arrived; // 주문 → 도착 시각
    std::map<std::string, std::string> pending;  // 끊긴 로봇의 주문 → 받을 로봇을 기다리는 까닭 (넘기면 지운다)
    std::map<std::string, Handed> handed;        // 주문 → 넘긴 기록
    std::string folder;
    bool finished = false;
  };
  void loop();
  void setup(const Robot& robot, std::uint64_t app);  // 그 App 에게 지도 배포 + 불러오기 (자기 스레드)
  std::vector<fleet::Job> due_jobs_locked();  // 보낼 시각이 된 주문 (잠금 안에서 고른다). 받을 로봇을 기다리는 주문은 빼고
  void orphan_locked(const std::string& name);   // 끊긴 로봇이 아직 닿지 않은 주문을 받을 로봇을 기다리게 한다
  void hand_over_locked();                       // 기다리는 주문마다 받을 로봇을 고른다 (없으면 까닭을 남기고 다음 걸음에 다시)
  std::vector<std::pair<std::string, std::string>> parking_locked();  // 지금 출발점으로 돌려보낼 로봇 (이름 · 출발점) — 주문을 넘긴 뒤 다시 붙어 정점에 선 로봇
  [[nodiscard]] bool has_order_locked(const std::string& name) const;  // 아직 닿지 않은 주문을 맡고 있다 (받을 로봇을 기다리는 주문은 빼고)
  void release(const fleet::Job& job);        // 교통 관제에 넘긴다 (잠금 밖)
  void finish_run_locked();
  [[nodiscard]] double now_wall() const;
  // 미션 시계: 로봇들의 시각 (odom 의 stamp — 시뮬레이터면 시뮬 시각, 실기면 실제 시각). 로봇 소식이 없으면 벽시계.
  //   시뮬레이터가 실시간보다 느리게 돌아도 (예: 0.76 배) 도착 시각 · 내보내는 때가 로봇이 실제로 겪은 시간으로 잰다
  [[nodiscard]] double now_mission() const;
  std::atomic<double> robot_clock_{0.0};  // 받은 odom stamp 중 가장 늦은 것
  srf_engine::Subscription<srf_engine::msgs::Odometry> odom_sub_;

  TrafficSchedulerNode& traffic_;
  AvoidNode* avoid_;
  fleet::Mission mission_;
  std::string artifacts_;
  mutable std::mutex mutex_;
  std::map<std::string, Robot> robots_;
  std::optional<Run> run_;
  std::set<std::string> parking_;  // 주문을 넘긴 뒤 다시 붙은 로봇 — 서면 출발점으로 돌려보낸다
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace multi_control
