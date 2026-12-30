#pragma once
// 교통 관제 (viz 중앙 서버의 노드 — Open-RMF 의 교통 일정 · 어댑터 자리): 로봇마다 그래프 경로를 정점 하나씩 나눠 보내고,
//   다음 정점 · 그 차선 · 정점의 공용 구간 (mutex) 을 다른 로봇이 쓰고 있으면 지금 정점에서 기다린다.
//   - 로봇은 서 있는 정점 · 가는 정점과 그 공용 구간을 잡는다. 정점에 닿으면 떠난 정점과 이제 안 쓰는 공용 구간을 놓는다.
//   - 구간 목표 = 그 로봇 App 의 navigate_to_pose (srf-nav bt_navigator, 지도 좌표 · 차선 방향). 실패하면 1 초 뒤 같은 구간을 다시 보낸다.
//   걸음은 자기 스레드 (5 Hz) — 로봇에 보내는 서비스 호출이 viz 의 다른 일을 막지 않게.
#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "nodes/fleet/fleet.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_nav/msgs.hpp"

namespace multi_control {

class TrafficSchedulerNode final : public srf_engine::Node {
 public:
  TrafficSchedulerNode(srf_engine::Context& context, fleet::Graph graph);
  ~TrafficSchedulerNode() override;

  // 로봇을 정점에 둔다 (출발점 — 그 정점과 공용 구간을 잡는다). 이미 있으면 그대로
  void place(const std::string& robot, const std::string& vertex);
  // 목적지로 보낸다. 다 가면 done (스레드: 이 노드의 걸음). 가는 중이면 false
  bool assign(const std::string& robot, const std::string& goal, const std::string& order, std::function<void()> done);
  std::string cancel_all();  // 모든 로봇의 경로를 비우고 주행 목표를 취소한다. 돌려주는 것 = 취소가 안 닿은 로봇 ("a, b")
  // cancel_all 을 이 노드의 스레드가 곧 (0.2 초 안에, 다음 구간을 보내기 전에) 하게 한다. 기다리지 않으니 받은 메시지의 콜백에서 불러도 된다 — cancel_all 은 답을 그 스레드로 받아야 해서 거기서는 막힌다
  void halt() { ++halts_; }
  [[nodiscard]] unsigned halts() const { return halts_; }  // 지금까지 몇 번
  void remove(const std::string& robot);  // 연결이 끊긴 로봇을 잊는다 (잡은 정점 · 공용 구간을 놓는다 — 다시 붙으면 place 부터)
  [[nodiscard]] srf_engine::Json status() const;  // 로봇마다 정점 · 다음 정점 · 기다림 · 잡은 공용 구간
  [[nodiscard]] const fleet::Graph& graph() const { return graph_; }

 private:
  using Nav = srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult>;
  struct Robot {
    int at = -1;                 // 서 있는 정점 (가는 중이면 떠난 정점)
    std::vector<int> path;       // 남은 정점 (다음부터)
    int heading = -1;            // 가는 정점 (-1 = 서 있다)
    std::string order, goal, waiting;  // 맡은 주문 · 목적지 · 기다리는 까닭
    std::shared_ptr<srf_engine::ClientGoalHandle<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult>> handle;
    bool unsure = false;         // 목표를 보냈는데 답이 없었다: 로봇이 받았을 수도 있다
    double retry_at = 0.0;       // 실패한 구간을 다시 보낼 시각
    std::function<void()> done;
    std::set<std::string> mutexes;  // 잡은 공용 구간
  };
  void loop();
  void step();
  bool send_segment(const std::string& name, Robot& robot, int next);
  [[nodiscard]] bool vertex_free(const std::string& name, int vertex) const;
  [[nodiscard]] bool mutex_free(const std::string& name, const std::string& mutex) const;
  [[nodiscard]] std::set<std::string> mutexes_for(int vertex, int from) const;  // 그 정점 · 들어오는 차선의 공용 구간

  fleet::Graph graph_;
  Nav nav_;
  mutable std::mutex mutex_;
  std::map<std::string, Robot> robots_;
  std::atomic<unsigned> halts_{0};
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace multi_control
