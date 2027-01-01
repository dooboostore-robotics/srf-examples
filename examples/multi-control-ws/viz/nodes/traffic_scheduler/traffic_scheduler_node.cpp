#include "nodes/traffic_scheduler/traffic_scheduler_node.hpp"

#include <any>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "srf_engine/math.hpp"
#include "srf_engine/net/publish_target_scope.hpp"
#include "srf_engine/util/i18n/text.hpp"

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
  auto& robot = robots_[name] = {};
  robot.at = graph_.find(vertex);
  robot.mutexes = mutexes_for(robot.at, -1);
}

bool TrafficSchedulerNode::driving(const std::string& robot) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = robots_.find(robot);
  return it != robots_.end() && (it->second.heading >= 0 || !it->second.path.empty());
}

void TrafficSchedulerNode::leave(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = robots_.find(name);
  if (it == robots_.end() || it->second.heading >= 0 || !it->second.path.empty()) return;  // 미션이 모는 중: 그대로 (RTS 가 먼저 거절한다)
  it->second = {};  // 끊겼다 다시 붙은 로봇이 가던 정점 (toward) 도 놓는다: 새 목표가 옛 목표를 밀어냈다
  it->second.waiting = srf_engine::i18n::english("multi-control-ws.traffic_scheduler.off_the_graph");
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

bool TrafficSchedulerNode::assign(const std::string& name, const std::string& goal, const std::string& order, std::function<void()> done) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto& robot = robots_[name];
    if (robot.at < 0 || robot.heading >= 0 || !robot.path.empty()) return false;
    auto path = graph_.path(robot.toward >= 0 ? robot.toward : robot.at, graph_.find(goal));
    if (path.empty()) return false;
    if (robot.toward < 0) path.erase(path.begin());  // 지금 정점
    if (!path.empty()) {
      robot.path = std::move(path), robot.order = order, robot.goal = goal, robot.done = std::move(done), robot.waiting.clear();
      return true;
    }
  }
  if (done) done();  // 이미 그 자리 (잠금 밖에서 — 부르는 쪽이 자기 잠금을 잡고 있어도 엉키지 않게)
  return true;
}

std::string TrafficSchedulerNode::cancel_all() {
  std::lock_guard<std::mutex> lock(mutex_);
  std::string failed;
  for (auto& [name, robot] : robots_) {
    robot.path.clear(), robot.done = nullptr, robot.order.clear(), robot.goal.clear(), robot.waiting.clear();
    if (robot.handle || robot.unsure) {
      srf_engine::net::detail::PublishTargetScope scope(srf_engine::net::app_named(name));  // 그 로봇의 bt_navigator 에게만 (ActionClient 에 받을 App 인자가 없다 — srf-viz web_rpc 와 같은 방법)
      try {
        if (robot.handle) nav_.cancel(robot.handle->goal_id());
        else nav_.cancel_all_goals();  // 번호를 모른다
        robot.unsure = false;
      } catch (const std::exception& error) {
        failed += (failed.empty() ? "" : ", ") + name;
        std::fprintf(stderr, "[traffic_scheduler] %s: the cancel was not answered: %s\n", name.c_str(), error.what());
      }
    }
  }
  return failed;
}

void TrafficSchedulerNode::disconnected(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = robots_.find(name);
  if (it == robots_.end()) return;
  Robot& robot = it->second;
  robot.path.clear(), robot.done = nullptr, robot.order.clear(), robot.goal.clear(), robot.waiting.clear();
  if (robot.heading >= 0) robot.toward = robot.heading, robot.heading = -1;
  robot.handle.reset();
  robot.unsure = robot.toward >= 0;  // 아직 가고 있을 수 있다: 멈추기는 다시 붙은 뒤에도 이 로봇에게 말한다
}

std::set<std::string> TrafficSchedulerNode::mutexes_for(int vertex, int from) const {
  std::set<std::string> out;
  if (vertex >= 0 && !graph_.vertices()[static_cast<std::size_t>(vertex)].mutex.empty()) out.insert(graph_.vertices()[static_cast<std::size_t>(vertex)].mutex);
  if (const auto* lane = graph_.lane(from, vertex); lane != nullptr && !lane->mutex.empty()) out.insert(lane->mutex);
  return out;
}

bool TrafficSchedulerNode::vertex_free(const std::string& name, int vertex) const {
  for (const auto& [other, robot] : robots_) {
    if (other != name && (robot.at == vertex || robot.heading == vertex || robot.toward == vertex)) return false;
  }
  return true;
}

bool TrafficSchedulerNode::mutex_free(const std::string& name, const std::string& mutex) const {
  for (const auto& [other, robot] : robots_) {
    if (other != name && robot.mutexes.count(mutex) != 0) return false;
  }
  return true;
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
    robot.unsure = false;
  } catch (const srf_engine::ServiceNotFoundError&) {  // 받은 로봇이 없다
    robot.handle.reset();
    return false;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", srf_engine::i18n::text("multi-control-ws.traffic_scheduler.traffic_scheduler_not_sent", name.c_str(), to.name.c_str(), error.what()).c_str());
    robot.unsure = true, robot.toward = next;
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
    if (robot.heading >= 0) {  // 가는 중: 결과를 본다
      auto status = robot.handle ? robot.handle->status() : srf_engine::GoalStatus::Aborted;
      std::string error;
      if (status == srf_engine::GoalStatus::Succeeded) {
        // srf 액션은 서버가 결과를 돌려주기만 하면 Succeeded 다 — bt_navigator 의 실패 (경로 없음 · 막힘 · 복구 실패) 는 결과의 error_code 에 있다.
        //   보지 않으면 못 간 구간을 간 것으로 쳐서 로봇이 서 있지 않은 정점을 잡고 다음 구간을 보낸다
        const auto result = robot.handle->result(0.0);
        if (const auto* nav = std::any_cast<srf_nav::NavigateToPoseResult>(&result.result); nav && nav->error_code != srf_nav::NavigateToPoseResult::NONE) {
          status = srf_engine::GoalStatus::Aborted, error = nav->error_msg;
        }
      }
      if (status == srf_engine::GoalStatus::Succeeded) {
        robot.at = robot.heading, robot.heading = robot.toward = -1, robot.handle.reset();
        robot.mutexes = mutexes_for(robot.at, -1);  // 떠난 정점 · 차선의 공용 구간을 놓고, 선 정점의 것만 남긴다
        if (!robot.path.empty()) robot.path.erase(robot.path.begin());
        if (robot.path.empty()) {
          auto done = std::move(robot.done);
          robot.done = nullptr, robot.order.clear(), robot.goal.clear();
          if (done) arrived.push_back(std::move(done));
        }
      } else if (status == srf_engine::GoalStatus::Aborted || status == srf_engine::GoalStatus::Rejected || status == srf_engine::GoalStatus::Canceled ||
                 status == srf_engine::GoalStatus::Unknown) {
        if (status == srf_engine::GoalStatus::Unknown) robot.toward = robot.heading;  // 끊겼다: 로봇은 계속 간다
        robot.heading = -1, robot.handle.reset(), robot.retry_at = t + 1.0;  // 다시 보낸다 (잡은 것은 그대로)
        if (!robot.path.empty()) {  // 비었으면 cancel_all 이 멈춘 것이다: 다시 보낼 것이 없다
          robot.waiting = status == srf_engine::GoalStatus::Unknown ? srf_engine::i18n::english("multi-control-ws.traffic_scheduler.disconnected_sent_again_when_it") : srf_engine::i18n::english("multi-control-ws.traffic_scheduler.the_drive_failed_sending_again");
          if (!error.empty()) robot.waiting += ": " + error;
        }
      }
      continue;
    }
    if (robot.path.empty() || t < robot.retry_at) continue;
    const int next = robot.path.front();
    if (!vertex_free(name, next)) {
      robot.waiting = std::string(srf_engine::i18n::english("multi-control-ws.traffic_scheduler.another_robot_is_on_the")) + ": " + graph_.vertices()[static_cast<std::size_t>(next)].name;
      continue;
    }
    const auto need = mutexes_for(next, robot.at);
    std::string busy;
    for (const auto& m : need) {
      if (!mutex_free(name, m)) busy = m;
    }
    if (!busy.empty()) {
      robot.waiting = std::string(srf_engine::i18n::english("multi-control-ws.traffic_scheduler.another_robot_is_in_the")) + ": " + busy;
      continue;
    }
    robot.waiting.clear();
    robot.mutexes.insert(need.begin(), need.end());
    robot.heading = next;
    if (!send_segment(name, robot, next)) {
      robot.heading = -1, robot.retry_at = t + 1.0;
      robot.waiting = srf_engine::i18n::english("multi-control-ws.traffic_scheduler.the_next_goal_was_not");
    }
  }
  lock.unlock();
  for (auto& done : arrived) done();
}

void TrafficSchedulerNode::loop() {
  unsigned done = 0;
  while (!stop_) {
    if (const unsigned halts = halts_; halts != done) cancel_all(), done = halts;
    step();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
}

srf_engine::Json TrafficSchedulerNode::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  srf_engine::Json out = srf_engine::Json::object();
  const auto vname = [this](int v) { return v >= 0 ? graph_.vertices()[static_cast<std::size_t>(v)].name : std::string(); };
  for (const auto& [name, robot] : robots_) {
    srf_engine::Json r = srf_engine::Json::object();
    r["at"] = vname(robot.at);
    r["heading"] = vname(robot.heading >= 0 ? robot.heading : robot.toward);
    r["order"] = robot.order;
    r["goal"] = robot.goal;
    r["waiting"] = robot.waiting;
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
