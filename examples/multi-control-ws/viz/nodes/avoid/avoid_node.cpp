#include "nodes/avoid/avoid_node.hpp"

#include <array>
#include <cmath>
#include <vector>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/net/net_peer.hpp"

namespace multi_control {

namespace {
// 터틀봇 몸 (base_footprint 기준, engine/engine.cpp 의 footprint 와 같다): 앞 0.069 · 뒤 -0.197 · 폭 ±0.133 에 둘레 여유를 더해 2.5 cm 마다 점 (costmap 칸 5 cm 를 빈틈없이).
//   구름 둘:
//   - local (fleet_obstacles_local, 여유 kPadLocal): RPP 가 자기 몸 (footprint) 으로 앞 경로 · 제자리 회전을 검사한다. 작게 — 크면 모인 로봇 (gather.hpp 0.6 m 칸) 이
//     끝 방향으로 돌다 옆 로봇에 닿는다고 멈춘다 (5 cm 로 시험하니 그랬다). 2 cm (Claude 제안값)
//   - global (fleet_obstacles, 여유 kPadPlan): planner 는 자기 몸을 반경 0.11 m 원으로 본다 (engine.cpp robot_radius — 좁은 길 때문). 몸 반폭 0.133 보다 2.3 cm 작아
//     같은 구름이면 planner 는 로봇 옆 틈 (0.22 ~ 0.27 m) 으로 길을 내고 RPP 는 그 길이 몸에 닿는다고 멈춘다 (모으기 시험에서 다시 계획 3 번 뒤 실패).
//     planner 쪽을 local 보다 반폭 차이 (0.023) 넉넉히 더 크게 — RPP 가 못 지나는 틈으로는 길을 안 낸다. 비켜 갈 때 몸 틈도 이만큼 (Claude 제안값)
constexpr double kPadLocal = 0.02, kPadPlan = 0.08;
constexpr double kFront = 0.069, kBack = -0.197, kHalf = 0.133, kStep = 0.025;
constexpr double kHeight = 0.1;      // 점 높이 (m) — 로봇의 장애물 층이 받는 높이 안 (engine.cpp 의 min · max_obstacle_height)
constexpr double kPeriod = 0.2;      // 보내는 주기 (초) — planner 는 1 초마다 다시 찾는다 (bt_navigator replanning_period)
const char* const kTopicPlan = "fleet_obstacles";         // global costmap (engine.cpp)
const char* const kTopicLocal = "fleet_obstacles_local";  // local costmap

void add_body(std::vector<std::array<float, 3>>& points, const AvoidNode::Pose& pose, double pad) {
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  for (double x = kBack - pad; x <= kFront + pad + 1e-9; x += kStep) {
    for (double y = -kHalf - pad; y <= kHalf + pad + 1e-9; y += kStep) {
      points.push_back({static_cast<float>(pose.x + c * x - s * y), static_cast<float>(pose.y + s * x + c * y), static_cast<float>(kHeight)});
    }
  }
}
}  // namespace

AvoidNode::AvoidNode(srf_engine::Context& context) : Node(context, "avoid") {
  tf_sub_ = subscribe<srf_engine::msgs::TFMessage>("tf", [this](const srf_engine::msgs::TFMessage& message) { on_tf(message); }, srf_engine::QOS_TF);
  timer_ = create_timer(kPeriod, [this] { publish_all(); });
}

void AvoidNode::on_tf(const srf_engine::msgs::TFMessage& message) {
  const auto origin = srf_engine::net::message_origin();
  if (!origin.remote()) return;  // 이 App (viz) 이 낸 tf 는 로봇 자리가 아니다
  const std::string name = origin.name.empty() ? srf_engine::net::app_name(origin.id) : origin.name;
  if (name.empty()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& t : message.transforms) {
    const bool map_odom = t.header.frame_id == "map" && t.child_frame_id == "odom";
    const bool odom_base = t.header.frame_id == "odom" && t.child_frame_id == "base_footprint";
    if (!map_odom && !odom_base) continue;  // 바퀴 · 팔 링크 tf 는 안 본다
    Robot& robot = robots_[name];
    Tf& slot = map_odom ? robot.map_odom : robot.odom_base;
    slot.x = t.transform.translation.x, slot.y = t.transform.translation.y, slot.yaw = srf_engine::math::yaw_of(t.transform.rotation), slot.have = true;
    robot.app = origin.id, robot.heard = std::chrono::steady_clock::now();
  }
}

std::optional<AvoidNode::Pose> AvoidNode::pose_of(const Robot& robot) {
  if (!robot.odom_base.have) return std::nullopt;
  const Tf& a = robot.map_odom;  // map → odom 이 아직 없으면 (지도 · localization 전) odom 을 지도로 본다
  const Tf& b = robot.odom_base;
  const double c = a.have ? std::cos(a.yaw) : 1.0, s = a.have ? std::sin(a.yaw) : 0.0;
  return Pose{a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.yaw + b.yaw};
}

std::map<std::string, AvoidNode::Pose> AvoidNode::poses() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::map<std::string, Pose> out;
  for (const auto& [name, robot] : robots_) {
    if (const auto p = pose_of(robot)) out[name] = *p;
  }
  return out;
}

std::optional<AvoidNode::Pose> AvoidNode::pose(const std::string& robot) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = robots_.find(robot);
  return it == robots_.end() ? std::nullopt : pose_of(it->second);
}

void AvoidNode::forget(const std::string& robot) {
  std::lock_guard<std::mutex> lock(mutex_);
  robots_.erase(robot);
}

srf_engine::Json AvoidNode::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  srf_engine::Json out = srf_engine::Json::object();
  const auto now = std::chrono::steady_clock::now();
  for (const auto& [name, robot] : robots_) {
    const auto p = pose_of(robot);
    if (!p) continue;
    srf_engine::Json r = srf_engine::Json::object();
    r["x"] = p->x, r["y"] = p->y, r["yaw"] = p->yaw, r["age"] = std::chrono::duration<double>(now - robot.heard).count();
    out[name] = std::move(r);
  }
  return out;
}

void AvoidNode::publish_all() {
  std::map<std::string, std::uint64_t> connected;  // 지금 붙은 로봇 (이름 → App id) — 보낼 곳
  if (const auto* network = context().peer_network()) {
    for (const auto& peer : network->peers()) connected[peer.name] = peer.id;
  }
  const auto all = poses();
  for (const auto& [name, app] : connected) {
    std::vector<std::array<float, 3>> plan, local;
    for (const auto& [other, pose] : all) {
      if (other == name) continue;
      add_body(plan, pose, kPadPlan);
      add_body(local, pose, kPadLocal);
    }
    // 다른 로봇이 없으면 빈 구름 — 받는 쪽 장애물 층이 지난 것을 지운다. stamp 0 = 받는 로봇의 최신 tf 로 옮긴다
    publish(kTopicPlan, srf_engine::make_cloud(plan, {}, "map", 0.0), srf_engine::QOS_SENSOR_DATA, srf_engine::net::app_id(app));
    publish(kTopicLocal, srf_engine::make_cloud(local, {}, "map", 0.0), srf_engine::QOS_SENSOR_DATA, srf_engine::net::app_id(app));
  }
}

}  // namespace multi_control
