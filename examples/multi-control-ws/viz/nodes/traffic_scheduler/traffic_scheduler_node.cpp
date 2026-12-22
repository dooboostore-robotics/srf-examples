#include "nodes/traffic_scheduler/traffic_scheduler_node.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>

#include "srf_engine/math.hpp"
#include "srf_engine/net/origin.hpp"

namespace multi_control {

namespace {
double wall_now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
}  // namespace

TrafficSchedulerNode::TrafficSchedulerNode(srf_engine::Context& context, fleet::Graph graph)
    : Node(context, "traffic_scheduler"), graph_(std::move(graph)), nav_(*this, srf_nav::NAVIGATE_TO_POSE_ACTION), thread_([this] { loop(); }) {}

TrafficSchedulerNode::~TrafficSchedulerNode() {
  stop_ = true;
  thread_.join();
}

void TrafficSchedulerNode::place(const std::string& name, const std::string& vertex) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto& robot = robots_[name];
  if (robot.at >= 0) return;
  robot.at = graph_.find(vertex);
  robot.mutexes = mutexes_for(robot.at, -1);
}

bool TrafficSchedulerNode::assign(const std::string& name, const std::string& goal, const std::string& order, std::function<void()> done) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto& robot = robots_[name];
    if (robot.lost || robot.at < 0 || robot.heading >= 0 || !robot.path.empty()) return false;
    auto path = graph_.path(robot.at, graph_.find(goal));
    if (path.empty()) return false;
    path.erase(path.begin());  // 지금 정점
    if (!path.empty()) {
      robot.path = std::move(path), robot.order = order, robot.goal = goal, robot.done = std::move(done), robot.waiting.clear();
      return true;
    }
  }
  if (done) done();  // 이미 그 자리 (잠금 밖에서 — 부르는 쪽이 자기 잠금을 잡고 있어도 엉키지 않게)
  return true;
}

void TrafficSchedulerNode::cancel_all() {
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto& [name, robot] : robots_) {
    robot.path.clear(), robot.done = nullptr, robot.order.clear(), robot.goal.clear();
    if (!robot.lost) robot.waiting.clear();  // 끊긴 로봇은 막아 둔 채 그대로
    if (robot.handle) {
      srf_engine::net::detail::PublishTargetScope scope(srf_engine::net::app_named(name));  // 그 로봇의 bt_navigator 에게만 (ActionClient 에 받을 App 인자가 없다 — srf-viz web_rpc 와 같은 방법)
      try {
        nav_.cancel(robot.handle->goal_id());
      } catch (const std::exception&) {
      }
    }
  }
}

void TrafficSchedulerNode::remove(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  robots_.erase(name);
}

void TrafficSchedulerNode::hold(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = robots_.find(name);
  if (it == robots_.end()) return;
  auto& robot = it->second;
  // 주문은 버린다 (배차가 다른 로봇에게 넘기거나, 다시 붙으면 이 로봇에게 다시 준다). 보낸 구간 목표는 로봇이 스스로 거두거나 (bt_navigator cancel_on_sender_loss) 끝 정점까지 간다 — 어느 쪽이든 두 정점 사이에 있다
  robot.lost = true, robot.path.clear(), robot.done = nullptr, robot.order.clear(), robot.goal.clear(), robot.handle.reset();
  const auto vname = [this](int v) { return graph_.vertices()[static_cast<std::size_t>(v)].name; };
  robot.waiting = robot.at < 0        ? "연결 끊김 — 그래프 밖이라 막을 정점이 없다"
                  : robot.heading < 0 ? "연결 끊김 — 정점 " + vname(robot.at) + " 을 막아 둔다"
                                      : "연결 끊김 — " + vname(robot.at) + " → " + vname(robot.heading) + " 차선을 막아 둔다";
}

bool TrafficSchedulerNode::resume(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = robots_.find(name);
  if (it == robots_.end() || !it->second.lost) return false;
  // 가던 차선이 있으면 걸음이 끝 정점을 다시 보낸다 (끊긴 동안 취소됐거나 결과를 못 받았다 — 이미 닿았으면 바로 성공)
  it->second.lost = false, it->second.retry_at = 0.0, it->second.waiting.clear();
  return true;
}

std::set<std::string> TrafficSchedulerNode::mutexes_for(int vertex, int from) const {
  std::set<std::string> out;
  if (vertex >= 0 && !graph_.vertices()[static_cast<std::size_t>(vertex)].mutex.empty()) out.insert(graph_.vertices()[static_cast<std::size_t>(vertex)].mutex);
  if (const auto* lane = graph_.lane(from, vertex); lane != nullptr && !lane->mutex.empty()) out.insert(lane->mutex);
  return out;
}

std::string TrafficSchedulerNode::vertex_user(const std::string& name, int vertex) const {
  for (const auto& [other, robot] : robots_) {
    if (other != name && (robot.at == vertex || robot.heading == vertex)) return other;
  }
  return {};
}

std::string TrafficSchedulerNode::mutex_user(const std::string& name, const std::string& mutex) const {
  for (const auto& [other, robot] : robots_) {
    if (other != name && robot.mutexes.count(mutex) != 0) return other;
  }
  return {};
}

std::string TrafficSchedulerNode::blocked_by(const std::string& what, const std::string& other) const {
  const auto it = robots_.find(other);
  if (it != robots_.end() && it->second.lost) return what + " 에 연결 끊긴 " + other + " 이 있다 — 다시 붙을 때까지 기다린다";
  return what + " 을 다른 로봇이 쓴다";
}

bool TrafficSchedulerNode::send_segment(const std::string& name, Robot& robot, int next) {
  const auto& from = graph_.vertices()[static_cast<std::size_t>(robot.at)];
  const auto& to = graph_.vertices()[static_cast<std::size_t>(next)];
  srf_nav::NavigateToPoseGoal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = now();
  goal.pose.pose.position = {to.x, to.y, 0.0};
  // 방향: 차선을 따라 (마지막 정점이면 들어온 방향 그대로)
  goal.pose.pose.orientation = srf_engine::math::from_yaw(std::atan2(to.y - from.y, to.x - from.x));
  try {
    srf_engine::net::detail::PublishTargetScope scope(srf_engine::net::app_named(name));  // 그 로봇의 bt_navigator 에게만 (ActionClient 에 받을 App 인자가 없다 — srf-viz web_rpc 와 같은 방법)
    robot.handle = nav_.send_goal(goal);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[traffic_scheduler] %s → %s 보내기 실패: %s\n", name.c_str(), to.name.c_str(), error.what());
    robot.handle.reset();
    return false;
  }
  return robot.handle && robot.handle->accepted();
}

void TrafficSchedulerNode::step() {
  std::vector<std::function<void()>> arrived;  // 도착 콜백은 잠금을 놓은 뒤에 부른다 (디스패처가 자기 잠금을 잡고 assign 을 부르면 엉킨다)
  std::unique_lock<std::mutex> lock(mutex_);
  const double t = wall_now();
  for (auto& [name, robot] : robots_) {
    if (robot.lost) continue;  // 연결 끊김: 잡은 자리를 그대로 막아 둔다 (hold)
    if (robot.heading >= 0 && !robot.handle) {  // 다시 붙은 로봇의 가던 차선: 끝 정점을 다시 보낸다
      if (t >= robot.retry_at && !send_segment(name, robot, robot.heading)) {
        robot.retry_at = t + 1.0, robot.waiting = "구간 목표를 못 보냈다 — 다시 보낸다";
      }
      continue;
    }
    if (robot.heading >= 0) {  // 가는 중: 결과를 본다
      const auto status = robot.handle ? robot.handle->status() : srf_engine::GoalStatus::Aborted;
      if (status == srf_engine::GoalStatus::Succeeded) {
        robot.at = robot.heading, robot.heading = -1, robot.handle.reset();
        robot.mutexes = mutexes_for(robot.at, -1);  // 떠난 정점 · 차선의 공용 구간을 놓고, 선 정점의 것만 남긴다
        if (!robot.path.empty()) robot.path.erase(robot.path.begin());
        if (robot.path.empty()) {
          auto done = std::move(robot.done);
          robot.done = nullptr, robot.order.clear(), robot.goal.clear();
          if (done) arrived.push_back(std::move(done));
        }
      } else if (status == srf_engine::GoalStatus::Aborted || status == srf_engine::GoalStatus::Rejected || status == srf_engine::GoalStatus::Canceled) {
        robot.heading = -1, robot.handle.reset(), robot.retry_at = t + 1.0;  // 다시 보낸다 (잡은 것은 그대로)
        robot.waiting = "주행 실패 — 다시 보낸다";
      }
      continue;
    }
    if (robot.path.empty() || t < robot.retry_at) continue;
    const int next = robot.path.front();
    if (const auto other = vertex_user(name, next); !other.empty()) {
      robot.waiting = blocked_by("정점 " + graph_.vertices()[static_cast<std::size_t>(next)].name, other);
      continue;
    }
    const auto need = mutexes_for(next, robot.at);
    std::string busy, other;
    for (const auto& m : need) {
      if (auto user = mutex_user(name, m); !user.empty()) busy = m, other = std::move(user);
    }
    if (!busy.empty()) {
      robot.waiting = blocked_by("공용 구간 " + busy, other);
      continue;
    }
    robot.waiting.clear();
    robot.mutexes.insert(need.begin(), need.end());
    robot.heading = next;
    if (!send_segment(name, robot, next)) {
      robot.heading = -1, robot.retry_at = t + 1.0;
      robot.waiting = "구간 목표를 못 보냈다 — 다시 보낸다";
    }
  }
  lock.unlock();
  for (auto& done : arrived) done();
}

void TrafficSchedulerNode::loop() {
  while (!stop_) {
    step();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
}

bool TrafficSchedulerNode::driving(const std::string& robot) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = robots_.find(robot);
  return it != robots_.end() && (it->second.heading >= 0 || !it->second.path.empty());
}

std::string TrafficSchedulerNode::lost_block(const std::string& name, const std::string& goal) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = robots_.find(name);
  if (it == robots_.end() || it->second.at < 0) return "그래프 밖에 있다";
  const auto path = graph_.path(it->second.at, graph_.find(goal));
  if (path.empty()) return goal + " 로 가는 길이 없다";
  const auto vname = [this](int v) { return graph_.vertices()[static_cast<std::size_t>(v)].name; };
  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto need = mutexes_for(path[i], path[i - 1]);
    for (const auto& [other, robot] : robots_) {
      if (other == name || !robot.lost) continue;
      if (robot.at == path[i] || robot.heading == path[i]) return "연결 끊긴 " + other + " 이 " + vname(path[i]) + " 을 막고 있다";
      for (const auto& m : need) {
        if (robot.mutexes.count(m) != 0) return "연결 끊긴 " + other + " 이 공용 구간 " + m + " 을 잡고 있다";
      }
    }
  }
  return {};
}

void TrafficSchedulerNode::leave(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = robots_.find(name);
  if (it == robots_.end() || it->second.heading >= 0 || !it->second.path.empty()) return;  // 미션이 모는 중: 그대로 (RTS 가 먼저 거절한다)
  it->second.at = -1, it->second.mutexes.clear(), it->second.waiting = "그래프 밖 (RTS 로 옮김)";
}

void TrafficSchedulerNode::settle(const std::string& name, double x, double y, double tolerance) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = robots_.find(name);
  if (it == robots_.end() || it->second.at >= 0) return;
  int best = -1;
  double best_distance = tolerance;
  for (std::size_t v = 0; v < graph_.vertices().size(); ++v) {
    const auto& vertex = graph_.vertices()[v];
    const double distance = std::hypot(vertex.x - x, vertex.y - y);
    if (distance <= best_distance && vertex_free(name, static_cast<int>(v))) best = static_cast<int>(v), best_distance = distance;
  }
  if (best < 0) return;  // 정점 가까이가 아니다 (또는 다른 로봇이 섰다): 그래프 밖 그대로
  it->second.at = best, it->second.mutexes = mutexes_for(best, -1), it->second.waiting.clear();
}

srf_engine::Json TrafficSchedulerNode::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  srf_engine::Json out = srf_engine::Json::object();
  const auto vname = [this](int v) { return v >= 0 ? graph_.vertices()[static_cast<std::size_t>(v)].name : std::string(); };
  for (const auto& [name, robot] : robots_) {
    srf_engine::Json r = srf_engine::Json::object();
    r["at"] = vname(robot.at);
    r["heading"] = vname(robot.heading);
    r["order"] = robot.order;
    r["goal"] = robot.goal;
    r["waiting"] = robot.waiting;
    r["lost"] = robot.lost;
    srf_engine::Json path = srf_engine::Json::array();
    for (const int v : robot.path) path.push(vname(v));
    r["path"] = std::move(path);
    srf_engine::Json held = srf_engine::Json::array();
    for (const auto& m : robot.mutexes) held.push(m);
    r["mutexes"] = std::move(held);
    out[name] = std::move(r);
  }
  return out;
}

}  // namespace multi_control
