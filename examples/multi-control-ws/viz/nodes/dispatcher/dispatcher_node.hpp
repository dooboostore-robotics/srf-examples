#pragma once
// 배차 (viz 중앙 서버의 노드 — Open-RMF 의 작업 배정 자리). viz App 의 파일 (<artifacts>/viz — 시뮬레이션은 artifacts/viz) 을 쓴다:
//   maps/<지도>/  공유 지도 — 로봇이 붙으면 그 로봇의 map_catalog 에 파일을 넣고 (put_map_file) 불러오게 한다 (load_map: 지도 · localization ·
//                 시작 자세 = 그 로봇의 출발점 — markers.yaml 의 start 마커를 로봇마다 만들어 넣는다). 로봇은 SLAM 없이 같은 지도 위에서 자기 자리를 안다
//   fleet/mission.json · graph.yaml  미션 (lessons 21): run(policy, handoff) 이 계획을 세우고, 주문마다 보내는 시각이 되면 교통 관제 (TrafficSchedulerNode) 에 넘긴다.
//                 도착 시각을 재고, 끝나면 runs/<시각>/result.json 에 계획 · 실제 · 마지막 완료 시간을 남긴다
//   서비스 (화면 = viz/core/FleetClient 가 부른다. 요청의 String 은 JSON {policy, handoff}):
//     dispatcher/status  Trigger → String (JSON: 로봇마다 준비 · 교통, 도는 미션)
//     dispatcher/plan    String → String (계획 JSON) · dispatcher/run  String → Trigger · dispatcher/go_home, dispatcher/stop  Trigger
//     dispatcher/clear   String (로봇 이름) → Trigger: 끊긴 로봇을 사람이 치웠다
//     run · go_home · stop 은 한 줄에서 온 차례대로 돈다: 밀려 있던 run 이 stop 뒤에 시작하지 않게 (stop 만 Reentrant 로 빼지 않는다). 웹은 제 스레드에서 부르므로 commands_ 가 한 번에 하나로 막는다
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
#include "nodes/traffic_scheduler/traffic_scheduler_node.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"

namespace multi_control {

class DispatcherNode final : public srf_engine::Node {
 public:
  DispatcherNode(srf_engine::Context& context, TrafficSchedulerNode& traffic, fleet::Mission mission, std::string artifacts);
  ~DispatcherNode() override;

  [[nodiscard]] fleet::Plan plan(const std::string& policy, double handoff) const;
  [[nodiscard]] fleet::Mission present_mission() const;
  std::string go_home();  // 빈 문자열 = 보냈다, 아니면 이유
  // 미션을 시작한다 (모든 로봇이 준비 · 서 있을 때만). 못 하면 까닭을 돌려준다 (빈 문자열 = 시작)
  std::string run(const std::string& policy, double handoff);
  std::string stop();  // 남은 주문을 버리고 주행을 멈춘다 (빈 문자열 = 멈췄다, 아니면 멈추라는 말이 안 닿은 로봇). 미션의 로봇 하나라도 E-STOP 이 걸리면 스스로 그렇게 한다
  std::string clear(const std::string& name);  // 끊긴 로봇을 사람이 치웠다: 막아 둔 자리를 푼다 (빈 문자열 = 풀었다)
  void reset_robot(const std::string& name);  // 지도 배포부터 다시
  [[nodiscard]] srf_engine::Json status() const;

 private:
  struct Robot {
    fleet::MissionRobot spec;
    std::string state = "waiting";  // waiting (안 붙음) → map (지도 넣는 중) → ready (지도 위 · 출발점) · error
    std::string detail;
    double next_try = 0.0;
    std::uint64_t app = 0;  // 지도를 넣은 App 의 id (켤 때마다 새것): 같으면 연결만 끊겼던 것이다
    std::vector<double> clear_at;  // 이때마다 전역 costmap 의 센서 자국을 지운다 (벽시계, 지도를 넣은 뒤)
  };
  struct Run {
    fleet::Plan plan;
    double start = 0.0;                    // 벽시계 (초)
    std::map<std::string, double> sent;    // 주문 → 보낸 시각 (시작부터 초)
    std::map<std::string, double> arrived; // 주문 → 도착 시각
    std::set<std::string> lost;                  // 미션 중에 끊긴 로봇. 다시 붙어도 이 미션에서는 주문을 받지 않는다 (저절로 떠나지 않게)
    std::map<std::string, std::string> waiting;  // 끊긴 로봇의 주문 → 아직 못 넘긴 까닭
    std::map<std::string, std::string> handed;   // 넘긴 주문 → 끊긴 로봇
    std::string folder;
    bool finished = false;
    unsigned halts = 0;  // 시작할 때의 TrafficSchedulerNode::halts(): 달라지면 E-STOP 이 걸렸다
  };
  void create_services();
  void loop();
  void setup(Robot& robot);  // 지도 배포 + 불러오기 (자기 스레드)
  void forget_obstacles(const std::string& name);  // 자리를 잡기 전에 찍힌 것을 지운다: 3D 지도, costmap
  std::vector<fleet::Job> due_jobs_locked();  // 보낼 시각이 된 주문 (잠금 안에서 고른다)
  void hand_over_locked();                    // 끊긴 로봇의 주문을 다른 로봇에게
  void release(const fleet::Job& job);        // 교통 관제에 넘긴다 (잠금 밖)
  void finish_run_locked();
  [[nodiscard]] double now_wall() const;
  // 미션 시계: 로봇들의 시각 (odom 의 stamp — 시뮬레이터면 시뮬 시각, 실기면 실제 시각). 로봇 소식이 없으면 벽시계.
  //   시뮬레이터가 실시간보다 느리게 돌아도 (예: 0.76 배) 도착 시각 · 내보내는 때가 로봇이 실제로 겪은 시간으로 잰다
  [[nodiscard]] double now_mission() const;
  std::atomic<double> robot_clock_{0.0};  // 받은 odom stamp 중 가장 늦은 것
  srf_engine::Subscription<srf_engine::msgs::Odometry> odom_sub_;

  TrafficSchedulerNode& traffic_;
  fleet::Mission mission_;
  std::string artifacts_;
  std::mutex commands_;  // 로봇을 보내는 일과 멈추는 일은 한 번에 하나 (mutex_ 보다 먼저 잡는다)
  mutable std::mutex mutex_;
  std::map<std::string, Robot> robots_;
  std::optional<Run> run_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
  srf_engine::Subscription<srf_engine::msgs::Bool> e_stop_sub_;  // 로봇의 E-STOP 이 걸린 동안은 미션이 없다: 풀어도 저절로 다시 가지 않게
};

}  // namespace multi_control
