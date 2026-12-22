#include "nodes/rts/rts_node.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/net/origin.hpp"
#include "nodes/traffic_scheduler/traffic_scheduler_node.hpp"

namespace multi_control {

namespace {
// 꼬리표 "이름(id 16 자리)" → 그 App 하나 (srf-viz web_rpc 의 app_filter_from_tag 와 같은 규칙). 꼬리표가 아니면 그 이름의 App
srf_engine::net::AppFilter target_of(const std::string& tag) {
  constexpr std::size_t kId = 16;
  if (tag.size() > kId + 2 && tag.back() == ')' && tag[tag.size() - kId - 2] == '(') {
    const std::string hex = tag.substr(tag.size() - kId - 1, kId);
    if (hex.find_first_not_of("0123456789abcdef") == std::string::npos) return srf_engine::net::app_id(std::strtoull(hex.c_str(), nullptr, 16));
  }
  return srf_engine::net::app_named(tag);
}
std::string name_of(const std::string& tag) { return tag.substr(0, tag.find('(')); }
constexpr double kSettle = 0.25;  // 마지막 목표가 그래프 정점에서 이만큼 (m) 안이면 그 정점에 선 것으로 (대형 간격 0.5 m 의 반 — 두 로봇이 한 정점을 다투지 않게)
}  // namespace

RtsNode::RtsNode(srf_engine::Context& context, TrafficSchedulerNode* traffic)
    : Node(context, "rts"), traffic_(traffic), nav_(*this, srf_nav::NAVIGATE_TO_POSE_ACTION), thread_([this] { loop(); }) {}

bool RtsNode::busy(const std::string& tag) const { return traffic_ != nullptr && traffic_->driving(name_of(tag)); }

RtsNode::~RtsNode() {
  stop_ = true;
  thread_.join();
}

std::map<std::string, std::string> RtsNode::go(const std::map<std::string, std::vector<Pose>>& goals, bool append) {
  std::map<std::string, std::string> refused;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& [tag, poses] : goals) {
    if (poses.empty()) continue;
    if (busy(tag)) {
      refused[tag] = "Fleet 미션이 모는 중 (Fleet 정지 뒤에 보낸다)";
      continue;
    }
    auto& robot = robots_[tag];
    const bool going = robot.handle != nullptr;
    if (!append) robot.queue.clear();
    robot.queue.insert(robot.queue.end(), poses.begin(), poses.end());
    robot.why.clear();
    if (append && going) continue;  // 가는 중: 줄 뒤에 붙였다 — 지금 목표에 닿으면 걸음이 보낸다
    if (!send_front(tag, robot)) refused[tag] = robot.why;
  }
  return refused;
}

void RtsNode::stop(const std::vector<std::string>& robots) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& tag : robots) {
    if (const auto it = robots_.find(tag); it != robots_.end()) cancel(tag, it->second, "stopped");
  }
}

void RtsNode::stop_all() {
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto& [tag, robot] : robots_) cancel(tag, robot, "stopped");
}

srf_engine::Json RtsNode::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  srf_engine::Json out = srf_engine::Json::object();
  for (const auto& [tag, robot] : robots_) {
    srf_engine::Json r = srf_engine::Json::object();
    r["state"] = robot.state;
    r["why"] = robot.why;
    srf_engine::Json queue = srf_engine::Json::array();
    for (const auto& pose : robot.queue) {
      srf_engine::Json p = srf_engine::Json::object();
      p["x"] = pose.x, p["y"] = pose.y, p["yaw"] = pose.yaw;
      queue.push(std::move(p));
    }
    r["queue"] = std::move(queue);
    out[tag] = std::move(r);
  }
  return out;
}

void RtsNode::loop() {
  while (!stop_) {
    step();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
}

void RtsNode::step() {
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto& [tag, robot] : robots_) {
    if (!robot.handle) continue;
    if (busy(tag)) {  // 미션이 이 로봇을 잡았다 — 미션의 목표가 이미 RTS 목표를 밀어냈다. 거두지 않고 줄만 버린다
      robot.handle.reset(), robot.queue.clear(), robot.state = "taken", robot.why = "Fleet 미션이 넘겨받음";
      continue;
    }
    const auto status = robot.handle->status();
    if (status == srf_engine::GoalStatus::Succeeded) {
      robot.handle.reset();
      const Pose reached = robot.queue.empty() ? Pose{} : robot.queue.front();
      if (!robot.queue.empty()) robot.queue.pop_front();
      if (robot.queue.empty()) {
        robot.state = "done";
        if (traffic_) traffic_->settle(name_of(tag), reached.x, reached.y, kSettle);  // 정점 위면 미션이 다시 쓸 수 있다
      } else {
        (void)send_front(tag, robot);
      }
    } else if (status == srf_engine::GoalStatus::Aborted || status == srf_engine::GoalStatus::Rejected) {
      robot.handle.reset(), robot.queue.clear(), robot.state = "failed", robot.why = "주행 실패 (경로 없음 · 막힘 · 복구 실패)";
    } else if (status == srf_engine::GoalStatus::Canceled) {  // 이 노드가 거둔 것은 cancel() 이 먼저 지웠다 — 로봇 쪽에서 거뒀다 (관제와 끊겼다 다시 붙음 등)
      robot.handle.reset(), robot.queue.clear(), robot.state = "stopped", robot.why = "로봇이 목표를 거뒀다";
    }
  }
}

bool RtsNode::send_front(const std::string& tag, Robot& robot) {
  const Pose& pose = robot.queue.front();
  srf_nav::NavigateToPoseGoal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = now();
  goal.pose.pose.position = {pose.x, pose.y, 0.0};
  goal.pose.pose.orientation = srf_engine::math::from_yaw(pose.yaw);
  try {
    srf_engine::net::detail::PublishTargetScope scope(target_of(tag));  // 그 로봇의 bt_navigator 에게만 (교통 관제 · srf-viz web_rpc 와 같은 방법)
    robot.handle = nav_.send_goal(goal);
  } catch (const std::exception& error) {
    robot.handle.reset();
    robot.why = std::string("보내기 실패: ") + error.what();
  }
  if (robot.handle && robot.handle->accepted()) {
    robot.state = "going";
    if (traffic_) traffic_->leave(name_of(tag));  // 그래프 밖으로: 선 정점 · 공용 구간을 놓는다
    return true;
  }
  robot.handle.reset(), robot.queue.clear(), robot.state = "failed";
  if (robot.why.empty()) robot.why = "로봇이 목표를 받지 않았다";
  return false;
}

void RtsNode::cancel(const std::string& tag, Robot& robot, const std::string& state) {
  if (robot.handle) {
    try {
      srf_engine::net::detail::PublishTargetScope scope(target_of(tag));
      (void)nav_.cancel(robot.handle->goal_id());
    } catch (const std::exception&) {  // 끊긴 로봇: 로봇 쪽 cancel_on_sender_loss 가 거둔다
    }
  }
  robot.handle.reset(), robot.queue.clear(), robot.state = state, robot.why.clear();
}

}  // namespace multi_control
