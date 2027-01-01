#include "nodes/rts/rts_node.hpp"

#include <algorithm>
#include <any>
#include <chrono>
#include <cmath>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/util/i18n/text.hpp"
#include "srf_engine/net/message_origin.hpp"
#include "srf_engine/service/service_not_found_error.hpp"
#include "nodes/traffic_scheduler/traffic_scheduler_node.hpp"

namespace multi_control {

namespace {
// 꼬리표 "이름#id" 의 이름
std::string name_of(const std::string& tag) { return tag.substr(0, tag.find('#')); }
// srf 액션은 서버가 결과를 돌려주기만 하면 상태가 Succeeded 다 — bt_navigator 의 실패 (경로 없음 · 막힘 · 복구 실패) 는 결과의 error_code 에 있다.
//   실패면 그 까닭 (error_msg), 아니면 빈 문자열
template <class Handle>
std::string nav_error(Handle& handle) {
  const auto result = handle.result(0.0);
  const auto* nav = std::any_cast<srf_nav::NavigateToPoseResult>(&result.result);
  if (!nav || nav->error_code == srf_nav::NavigateToPoseResult::NONE) return {};
  return nav->error_msg.empty() ? "error " + std::to_string(nav->error_code) : nav->error_msg;
}
constexpr double kSettle = 0.25;  // 마지막 목표가 그래프 정점에서 이만큼 (m) 안이면 그 정점에 선 것으로 (모으기 칸 간격 gather::kSpacing 의 반보다 작게 — 두 로봇이 한 정점을 다투지 않게)
static_assert(kSettle * 2.0 <= gather::kSpacing, "two gathered robots must not stand on one vertex");
}  // namespace

RtsNode::RtsNode(srf_engine::Context& context, TrafficSchedulerNode* traffic)
    : Node(context, "rts"), traffic_(traffic), nav_(*this, srf_nav::NAVIGATE_TO_POSE_ACTION), thread_([this] { loop(); }) {
  // 지도는 낸 App 마다 따로 둔다: 공유 지도를 아직 못 받은 로봇은 자기 SLAM 지도 (다른 좌표) 를 낸다 — 마지막 것 하나를 쓰면 그 지도로 자리를 고른다
  map_sub_ = subscribe<srf_engine::msgs::OccupancyGrid>("map", [this](const srf_engine::msgs::OccupancyGrid& map) {
    auto copy = std::make_shared<const srf_engine::msgs::OccupancyGrid>(map);
    const std::uint64_t from = srf_engine::net::message_origin().id;
    std::lock_guard<std::mutex> lock(map_mutex_);
    maps_[from] = std::move(copy);
  }, srf_engine::QOS_LATCHED);
  tf_sub_ = subscribe<srf_engine::msgs::TFMessage>("tf", [this](const srf_engine::msgs::TFMessage& message) { on_tf(message); }, srf_engine::QOS_TF);
}

void RtsNode::on_tf(const srf_engine::msgs::TFMessage& message) {
  const auto origin = srf_engine::net::message_origin();
  if (!origin.remote()) return;  // 이 App (viz) 이 낸 tf 는 로봇 자리가 아니다
  const std::string name = origin.name.empty() ? srf_engine::net::app_name(origin.id) : origin.name;
  std::lock_guard<std::mutex> lock(place_mutex_);
  for (const auto& t : message.transforms) {
    const bool map_odom = t.header.frame_id == "map" && t.child_frame_id == "odom";
    const bool odom_base = t.header.frame_id == "odom" && t.child_frame_id == "base_footprint";
    if (!map_odom && !odom_base) continue;
    auto& place = places_[name];
    (map_odom ? place.map_odom : place.odom_base) = Pose{t.transform.translation.x, t.transform.translation.y, srf_engine::math::yaw_of(t.transform.rotation)};
    place.known = place.known || odom_base;
  }
}

bool RtsNode::busy(const std::string& tag) const { return traffic_ != nullptr && traffic_->driving(name_of(tag)); }

RtsNode::~RtsNode() {
  shutdown();  // 멤버보다 먼저: 도는 콜백이 멤버를 쓴다
  stop_ = true;
  thread_.join();
}

std::map<std::string, std::string> RtsNode::go(const std::map<std::string, std::vector<Pose>>& goals, bool append) {
  std::map<std::string, std::string> refused;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& [tag, poses] : goals) {
    if (poses.empty()) continue;
    if (busy(tag)) {
      refused[tag] = srf_engine::i18n::english("multi-control-ws.rts.a_mission_drives_this_app");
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

std::map<std::string, std::string> RtsNode::gather(const std::vector<gather::Mover>& movers, double x, double y, std::optional<double> yaw, bool append,
                                                   std::map<std::string, Pose>& placed) {
  const auto map = map_of(movers);
  std::vector<std::pair<double, double>> others;  // 모이지 않는 로봇 자리 (끊긴 로봇은 마지막 자리)
  {
    std::lock_guard<std::mutex> lock(place_mutex_);
    for (const auto& [name, place] : places_) {
      const bool moving = std::any_of(movers.begin(), movers.end(), [&](const gather::Mover& m) { return name_of(m.tag) == name; });
      const auto& [a, b] = std::pair(place.map_odom, place.odom_base);
      if (place.known && !moving) others.emplace_back(a.x + std::cos(a.yaw) * b.x - std::sin(a.yaw) * b.y, a.y + std::sin(a.yaw) * b.x + std::cos(a.yaw) * b.y);
    }
  }
  const auto slots = gather::plan(movers, x, y, yaw, map.get(), others);
  std::map<std::string, std::vector<Pose>> goals;
  std::map<std::string, std::string> refused;
  for (const auto& mover : movers) {
    const auto it = slots.find(mover.tag);
    if (it == slots.end()) {
      refused[mover.tag] = srf_engine::i18n::english("multi-control-ws.rts.no_free_place_near_the");
      continue;
    }
    goals[mover.tag] = {{it->second.x, it->second.y, it->second.yaw}};
    placed[mover.tag] = goals[mover.tag].front();
  }
  for (auto& [tag, why] : go(goals, append)) refused[tag] = why;
  return refused;
}

std::shared_ptr<const srf_engine::msgs::OccupancyGrid> RtsNode::map_of(const std::vector<gather::Mover>& movers) const {
  std::lock_guard<std::mutex> lock(map_mutex_);
  for (const auto& mover : movers) {  // 모이는 로봇 (꼬리표 순) 중 지도를 낸 첫 App 의 지도 — 그 로봇들이 서 있는 좌표
    const auto to = srf_engine::net::parse_app(mover.tag);
    for (const auto& [app, map] : maps_)
      if (app != 0 && to.matches(app)) return map;
  }
  return nullptr;  // 모이는 로봇 누구도 지도를 안 냈다: 벽을 안 보고 정한다 (다른 로봇 지도는 좌표가 다를 수 있어 쓰지 않는다)
}

bool RtsNode::has_map(const std::vector<gather::Mover>& movers) const { return map_of(movers) != nullptr; }

std::string RtsNode::stop(const std::vector<std::string>& robots) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::string failed, driven;
  for (const auto& tag : robots) {
    if (busy(tag)) driven += (driven.empty() ? "" : ", ") + tag;  // 미션의 목표는 이 노드가 거두지 않는다: 멈췄다고 하지 않는다
    else if (auto& robot = robots_[tag]; !(robot.unsure = true, cancel(tag, robot))) failed += (failed.empty() ? "" : ", ") + tag;  // 이 노드가 보내지 않은 목표 (끊기기 전의 미션, Navigation 패널) 도 거둔다
  }
  if (driven.empty()) return failed;
  return std::string(srf_engine::i18n::english("multi-control-ws.rts.a_mission_drives_this_app")) + ": " + driven + (failed.empty() ? "" : " · " + failed);
}

std::string RtsNode::stop_all() {
  std::lock_guard<std::mutex> lock(mutex_);
  std::string failed;
  for (auto& [tag, robot] : robots_) {
    if (!cancel(tag, robot)) failed += (failed.empty() ? "" : ", ") + tag;
  }
  return failed;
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
    if (robot.stopping) (void)cancel(tag, robot);  // 다시 붙었으면 닿는다
    if (!robot.handle) continue;
    if (busy(tag)) {  // 미션이 이 로봇을 잡았다 — 미션의 목표가 이미 RTS 목표를 밀어냈다. 거두지 않고 줄만 버린다
      robot.handle.reset(), robot.queue.clear(), robot.state = "taken", robot.why.clear();
      continue;
    }
    const auto status = robot.handle->status();
    if (const std::string error = status == srf_engine::GoalStatus::Succeeded ? nav_error(*robot.handle) : std::string(); !error.empty()) {
      robot.handle.reset(), robot.queue.clear(), robot.state = "failed", robot.why = std::string(srf_engine::i18n::english("multi-control-ws.rts.the_drive_failed")) + ": " + error;
    } else if (status == srf_engine::GoalStatus::Succeeded) {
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
      robot.handle.reset(), robot.queue.clear(), robot.state = "failed", robot.why = srf_engine::i18n::english("multi-control-ws.rts.the_drive_failed");
    } else if (status == srf_engine::GoalStatus::Unknown) {  // 끊겼다: 로봇은 받은 목표를 계속한다 (ROS 2 와 같다)
      robot.handle.reset(), robot.queue.clear(), robot.unsure = true, robot.state = "failed", robot.why = srf_engine::i18n::english("multi-control-ws.rts.disconnected_on_the_way");
    } else if (status == srf_engine::GoalStatus::Canceled) {  // 이 노드가 거둔 것은 cancel() 이 먼저 지웠다 — 다른 곳 ([취소 / 정지] 등) 에서 거뒀다
      robot.handle.reset(), robot.queue.clear(), robot.state = "stopped", robot.why.clear();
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
    robot.handle = nav_.send_goal(goal, {}, srf_engine::net::parse_app(tag));  // 그 로봇의 bt_navigator 에게만
    robot.unsure = robot.stopping = false;
  } catch (const srf_engine::ServiceNotFoundError& error) {  // 받은 로봇이 없다
    robot.handle.reset();
    robot.why = std::string(srf_engine::i18n::english("multi-control-ws.rts.not_sent")) + ": " + error.what();
  } catch (const std::exception& error) {
    robot.handle.reset(), robot.unsure = true;
    robot.why = std::string(srf_engine::i18n::english("multi-control-ws.rts.not_sent")) + ": " + error.what();
  }
  if (robot.handle && robot.handle->accepted()) {
    robot.state = "going";
    if (traffic_) traffic_->leave(name_of(tag));  // 그래프 밖으로: 선 정점 · 공용 구간을 놓는다
    return true;
  }
  robot.handle.reset(), robot.queue.clear(), robot.state = "failed";
  if (robot.why.empty()) robot.why = srf_engine::i18n::english("multi-control-ws.rts.the_app_refused_the_goal");
  return false;
}

bool RtsNode::cancel(const std::string& tag, Robot& robot) {
  bool reached = true;
  if (robot.handle || robot.unsure) {
    const auto to = srf_engine::net::parse_app(tag);
    try {
      if (context().services().owners(nav_.name() + "/cancel_goal", to).empty()) reached = false;  // 끊겼다 (ActionClient 는 받을 곳이 없어도 조용하다)
      else if (robot.handle) (void)robot.handle->cancel();
      else (void)nav_.cancel_all_goals(to);  // 번호를 모른다
    } catch (const std::exception&) {
      reached = false;
    }
  }
  if (robot.queue.empty() && !robot.handle && !robot.unsure && !robot.stopping) return true;  // 하던 것이 없다: 지난 결과를 그대로 보인다
  robot.handle.reset(), robot.queue.clear(), robot.why.clear();
  robot.unsure = robot.stopping = !reached;
  robot.state = reached ? "stopped" : "unstopped";
  return reached;
}

}  // namespace multi_control
