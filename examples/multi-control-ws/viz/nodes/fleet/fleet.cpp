#include "nodes/fleet/fleet.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <queue>
#include <stdexcept>

#include "srf_engine/util/yaml.hpp"

namespace multi_control::fleet {

namespace {
double round1(double v) { return std::round(v * 10.0) / 10.0; }
}  // namespace

Graph Graph::load(const std::string& path) {
  const srf_engine::Json root = srf_engine::yaml::load(path);
  const srf_engine::Json& level = root["levels"]["L1"];
  if (!level["vertices"].is_array() || !level["lanes"].is_array()) throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.fleet.graph_yaml_has_no_levels")) + ": " + path);
  Graph graph;
  for (const auto& row : level["vertices"].as_array()) {  // [x, y, {name, mutex, is_holding_point …}]
    const auto& items = row.as_array();
    if (items.size() < 3) throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.fleet.in_graph_yaml_a_vertex")) + ": " + path);
    Vertex v;
    v.x = items[0].as_double(), v.y = items[1].as_double();
    v.name = items[2]["name"].as_string();
    v.mutex = items[2]["mutex"].as_string();
    v.holding = items[2]["is_holding_point"].as_bool();
    graph.vertices_.push_back(v);
  }
  for (const auto& row : level["lanes"].as_array()) {  // [from, to, {mutex}]
    const auto& items = row.as_array();
    Lane lane;
    lane.from = static_cast<int>(items.at(0).as_int()), lane.to = static_cast<int>(items.at(1).as_int());
    if (items.size() > 2) lane.mutex = items[2]["mutex"].as_string();
    const int n = static_cast<int>(graph.vertices_.size());
    if (lane.from < 0 || lane.to < 0 || lane.from >= n || lane.to >= n) throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.fleet.a_lane_of_graph_yaml")) + ": " + path);
    const auto& a = graph.vertices_[static_cast<std::size_t>(lane.from)];
    const auto& b = graph.vertices_[static_cast<std::size_t>(lane.to)];
    lane.length = std::hypot(b.x - a.x, b.y - a.y);
    graph.lanes_.push_back(lane);
  }
  return graph;
}

int Graph::find(const std::string& name) const {
  for (std::size_t i = 0; i < vertices_.size(); ++i) {
    if (vertices_[i].name == name) return static_cast<int>(i);
  }
  return -1;
}

const Lane* Graph::lane(int from, int to) const {
  for (const auto& lane : lanes_) {
    if (lane.from == from && lane.to == to) return &lane;
  }
  return nullptr;
}

std::vector<int> Graph::path(int from, int to) const {
  const int n = static_cast<int>(vertices_.size());
  if (from < 0 || to < 0 || from >= n || to >= n) return {};
  std::vector<double> dist(static_cast<std::size_t>(n), std::numeric_limits<double>::infinity());
  std::vector<int> prev(static_cast<std::size_t>(n), -1);
  using Item = std::pair<double, int>;
  std::priority_queue<Item, std::vector<Item>, std::greater<>> open;
  dist[static_cast<std::size_t>(from)] = 0.0;
  open.push({0.0, from});
  while (!open.empty()) {  // Dijkstra (정점 20 개 남짓)
    const auto [d, v] = open.top();
    open.pop();
    if (d > dist[static_cast<std::size_t>(v)]) continue;
    for (const auto& lane : lanes_) {
      if (lane.from != v) continue;
      const double next = d + lane.length;
      if (next < dist[static_cast<std::size_t>(lane.to)]) {
        dist[static_cast<std::size_t>(lane.to)] = next, prev[static_cast<std::size_t>(lane.to)] = v;
        open.push({next, lane.to});
      }
    }
  }
  if (!std::isfinite(dist[static_cast<std::size_t>(to)])) return {};
  std::vector<int> out;
  for (int v = to; v != -1; v = prev[static_cast<std::size_t>(v)]) out.push_back(v);
  std::reverse(out.begin(), out.end());
  return out;
}

double Graph::distance(int from, int to) const {
  const auto p = path(from, to);
  if (p.empty()) return std::numeric_limits<double>::infinity();
  double sum = 0.0;
  for (std::size_t i = 1; i < p.size(); ++i) sum += lane(p[i - 1], p[i])->length;
  return sum;
}

Mission Mission::load(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.fleet.cannot_read_mission_json")) + ": " + path);
  const std::string text{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
  const auto parsed = srf_engine::Json::parse(text);
  if (!parsed) throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.fleet.mission_json_is_not_json")) + ": " + path);
  const srf_engine::Json& root = *parsed;
  Mission m;
  m.map = root["map"].as_string(), m.graph = root["graph"].as_string("graph.yaml"), m.reassign_order = root["reassign_order"].as_string();
  m.speed = root["speed"].as_double(0.185), m.handoff = root["handoff"].as_double(3.0);
  for (const auto& r : root["robots"].as_array()) {
    m.robots.push_back({r["key"].as_string(), r["name"].as_string(), r["home"].as_string(), r["order"].as_string(), r["goal"].as_string(),
                        r["yaw"].as_double(), r["backlog"].as_double()});
  }
  if (m.robots.empty() || m.map.empty()) throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.fleet.mission_json_has_no_map")) + ": " + path);
  return m;
}

Plan make_plan(const Mission& mission, const Graph& graph, const std::string& policy, double handoff) {
  if (policy != "keep" && policy != "reassign") throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.fleet.unknown_policy_keep_reassign")) + ": " + policy);
  if (!(handoff >= 0.0 && handoff <= 60.0)) throw std::runtime_error(srf_engine::i18n::english("multi-control-ws.fleet.the_handover_is_0_to"));  // NaN 도 여기서
  const auto travel = [&](const MissionRobot& robot, const std::string& goal) {  // 일방통행 거리 / 예측 속도 (0.1 초로 반올림 — mission.py 와 같다)
    const double d = graph.distance(graph.find(robot.home), graph.find(goal));
    if (!std::isfinite(d)) throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.fleet.there_is_no_way_to")) + ": " + robot.name + " → " + goal);
    return round1(d / mission.speed);
  };
  Plan plan;
  plan.policy = policy, plan.handoff = handoff;
  const MissionRobot* first = nullptr;  // reassign_order 의 처음 담당 (A)
  for (const auto& r : mission.robots) {
    if (r.order == mission.reassign_order) first = &r;
  }
  if (first == nullptr) throw std::runtime_error(srf_engine::i18n::english("multi-control-ws.fleet.no_robot_of_mission_json"));
  const MissionRobot* owner = first;
  double best = std::numeric_limits<double>::infinity();
  for (const auto& r : mission.robots) {  // 후보 차례 = 미션 차례 (A, B, C, D). 같으면 앞의 것 (A 먼저) — mission.py 의 solve 와 같다
    const double t = travel(r, first->goal);
    const double finish = r.backlog + t + (&r != first ? handoff : 0.0);
    plan.queue.push_back({r.key, r.name, r.backlog, t, round1(finish)});
    if (policy == "reassign" && finish < best - 1e-9) best = finish, owner = &r;
  }
  if (policy == "keep") owner = first;
  plan.owner = owner->name;
  for (const auto& r : mission.robots) {
    const MissionRobot* source = &r == first ? owner : &r == owner ? first : &r;  // A 와 새 담당자가 주문을 바꾼다
    const double release = r.backlog + (&r == owner && owner != first ? handoff : 0.0);
    plan.jobs.push_back({source->order, r.name, source->goal, release, round1(release + travel(r, source->goal))});
  }
  return plan;
}

srf_engine::Json Plan::to_json() const {
  srf_engine::Json out = srf_engine::Json::object();
  out["policy"] = policy;
  out["handoff"] = handoff;
  out["owner"] = owner;
  srf_engine::Json q = srf_engine::Json::array();
  for (const auto& c : queue) {
    srf_engine::Json row = srf_engine::Json::object();
    row["key"] = c.key, row["robot"] = c.name, row["left"] = c.left, row["travel"] = c.travel, row["finish"] = c.finish;
    q.push(std::move(row));
  }
  out["queue"] = std::move(q);
  srf_engine::Json js = srf_engine::Json::array();
  double last = 0.0;
  for (const auto& j : jobs) {
    srf_engine::Json row = srf_engine::Json::object();
    row["order"] = j.order, row["robot"] = j.robot, row["goal"] = j.goal, row["release"] = j.release, row["predicted"] = j.predicted;
    js.push(std::move(row));
    last = std::max(last, j.predicted);
  }
  out["jobs"] = std::move(js);
  out["predicted_last"] = last;
  return out;
}

}  // namespace multi_control::fleet
