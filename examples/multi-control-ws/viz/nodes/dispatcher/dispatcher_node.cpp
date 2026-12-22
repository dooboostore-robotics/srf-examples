#include "nodes/dispatcher/dispatcher_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <set>
#include <sstream>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/util/base64.hpp"
#include "srf_map/map_srv.hpp"

namespace multi_control {

namespace {
constexpr std::size_t kChunk = 192 * 1024;  // put_map_file 한 번에 (로봇 쪽 한계 256 KiB 안)
constexpr double kHomeTolerance = 0.35;     // 미션 시작: 로봇의 실제 자리가 출발 정점에서 이만큼 (m) 안 — 주행 도착 허용 0.20 + localization 흔들림 (Claude 제안값)

std::vector<std::uint8_t> read_file(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error("읽지 못했다: " + path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

// 로봇마다의 markers.yaml: 출발점 = start 마커 (map_catalog 가 불러온 뒤 initialpose 로 알린다) + 목적지 G1 ~ G4 (그래프의 goal 정점 — 레슨 경기장의 G 표지)
//   목적지는 어느 로봇이든 갈 수 있어 모든 로봇 지도에 같은 넷을 찍는다
std::string robot_markers(const fleet::Vertex& home, double yaw, const std::vector<fleet::Vertex>& vertices) {
  std::ostringstream out;
  out << "# srf map markers (map_marker) — viz 중앙 서버 (dispatcher) 가 이 로봇의 출발점 · 목적지로 만들었다\n"
      << "markers:\n  - name: " << home.name << "\n    kind: home\n    frame_id: map\n"
      << "    position: [" << home.x << ", " << home.y << ", 0]\n"
      << "    orientation: [0, 0, " << std::sin(yaw / 2.0) << ", " << std::cos(yaw / 2.0) << "]\n"
      << "    properties: {role: start}\n";
  for (const auto& vertex : vertices) {
    if (vertex.name.rfind("goal", 0) != 0) continue;
    out << "  - name: G" << vertex.name.substr(4) << "\n    kind: goal\n    frame_id: map\n"
        << "    position: [" << vertex.x << ", " << vertex.y << ", 0]\n    orientation: [0, 0, 0, 1]\n"
        << "    properties: {vertex: " << vertex.name << "}\n";
  }
  return out.str();
}
}  // namespace

DispatcherNode::DispatcherNode(srf_engine::Context& context, TrafficSchedulerNode& traffic, fleet::Mission mission, std::string artifacts, AvoidNode* avoid)
    : Node(context, "dispatcher"), traffic_(traffic), avoid_(avoid), mission_(std::move(mission)), artifacts_(std::move(artifacts)) {
  for (const auto& spec : mission_.robots) robots_[spec.name].spec = spec;
  odom_sub_ = subscribe<srf_engine::msgs::Odometry>("odom", [this](const srf_engine::msgs::Odometry& message) {
    const double t = static_cast<double>(message.header.stamp);
    double current = robot_clock_.load();
    while (t > current && !robot_clock_.compare_exchange_weak(current, t)) {
    }
  });
  thread_ = std::thread([this] { loop(); });
}

DispatcherNode::~DispatcherNode() {
  stop_ = true;
  thread_.join();
}

double DispatcherNode::now_wall() const { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

double DispatcherNode::now_mission() const {
  const double clock = robot_clock_.load();
  return clock > 0.0 ? clock : now_wall();
}

// 붙어 있지 않은 로봇 (waiting) 은 빼고 짠다 — 4 대 미션을 3 대로도 돌린다 (빠진 로봇의 주문은 없다)
fleet::Mission DispatcherNode::present_mission() const {
  fleet::Mission mission = mission_;
  std::lock_guard<std::mutex> lock(mutex_);
  std::erase_if(mission.robots, [this](const fleet::MissionRobot& r) { return robots_.at(r.name).state == "waiting"; });
  return mission;
}

fleet::Plan DispatcherNode::plan(const std::string& policy, double handoff) const { return fleet::make_plan(present_mission(), traffic_.graph(), policy, handoff); }

std::string DispatcherNode::run(const std::string& policy, double handoff) {
  fleet::Plan plan;
  try {
    plan = this->plan(policy, handoff);
  } catch (const std::exception& error) {
    return error.what();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (run_ && !run_->finished) return "미션이 이미 돌고 있다";
  for (const auto& [name, robot] : robots_) {
    if (robot.state != "ready" && robot.state != "waiting") return name + " 이 아직 준비되지 않았다 (" + robot.state + ")";
  }
  const auto traffic = traffic_.status();
  for (const auto& [name, robot] : robots_) {
    if (robot.state == "waiting") continue;  // 안 붙은 로봇은 이번 미션에서 빠졌다 (plan 이 이미 뺐다)
    if (traffic[name]["at"].as_string() != robot.spec.home || !traffic[name]["heading"].as_string().empty())
      return name + " 이 출발점 (" + robot.spec.home + ") 에 서 있지 않다 — 로봇을 출발점에 두고 다시";
    // 교통 관제는 이 관제가 보낸 것만 안다. 관제가 여럿이면 (SRF_VIZ_SERVER 쉼표 목록) 다른 관제가 옮겼을 수 있어 로봇이 내는 자리로 한 번 더 본다
    const int home = traffic_.graph().find(robot.spec.home);
    const auto pose = avoid_ ? avoid_->pose(name) : std::nullopt;
    if (home >= 0 && pose) {
      const auto& v = traffic_.graph().vertices()[static_cast<std::size_t>(home)];
      if (const double off = std::hypot(pose->x - v.x, pose->y - v.y); off > kHomeTolerance) {
        char text[64];
        std::snprintf(text, sizeof(text), "%.2f", off);
        return name + " 이 출발점 (" + robot.spec.home + ") 에서 " + text + " m 떨어져 있다 (다른 관제 · RTS 로 옮겼다) — 출발점에 두고 다시";
      }
    }
  }
  Run r;
  r.plan = std::move(plan);
  r.start = now_mission();
  char stamp[32];
  const std::time_t t = std::time(nullptr);
  std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&t));
  r.folder = artifacts_ + "/runs/" + std::string(stamp) + "_" + policy;
  run_ = std::move(r);
  parking_.clear();
  std::printf("[dispatcher] 미션 시작 %s (인계 %.0f 초) — %s 담당 %s\n", policy.c_str(), handoff, mission_.reassign_order.c_str(), run_->plan.owner.c_str());
  return {};
}

// 붙어 있는 로봇마다 자기 출발점으로 (교통 관제가 길 · 공용 구간을 나눈다). 미션 중에는 안 된다 — 먼저 정지
std::string DispatcherNode::go_home() {
  std::vector<std::pair<std::string, std::string>> targets;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (run_ && !run_->finished) return "미션이 돌고 있다 — 먼저 정지";
    for (const auto& [name, robot] : robots_)
      if (robot.state == "ready") targets.emplace_back(name, robot.spec.home);
  }
  if (targets.empty()) return "준비된 로봇이 없다";
  std::string failed;
  for (const auto& [name, home] : targets) {
    const bool ok = traffic_.assign(name, home, "home:" + name, [name] { std::printf("[dispatcher] %s 출발점 도착\n", name.c_str()); });
    if (!ok) failed += (failed.empty() ? "" : ", ") + name;
    else std::printf("[dispatcher] %s → %s (출발점으로)\n", name.c_str(), home.c_str());
  }
  return failed.empty() ? std::string{} : failed + " 을 보내지 못했다";
}

void DispatcherNode::stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (run_ && !run_->finished) run_->finished = true;
    parking_.clear();  // 사람이 멈췄다: 돌려보내지도 않는다
  }
  traffic_.cancel_all();
}

std::string DispatcherNode::clear_lost(const std::string& name) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = robots_.find(name);
    if (it == robots_.end()) return name + " 은 미션 로봇이 아니다";
    auto& robot = it->second;
    if (!robot.lost) return name + " 은 연결이 끊기지 않았다 — 붙어 있는 로봇은 치우지 않는다 (정지 · RTS 로 옮긴다)";
    if (robot.cleared) return name + " 은 이미 치웠다";
    // 다시 붙으면 새로 켜진 것처럼 (같은 App 이어도 지도 · 출발점부터 — 사람이 옮겼으니 끊긴 자리가 아니다)
    robot.cleared = true, robot.app = 0, robot.next_try = 0.0;
    robot.detail = "치움 — 다시 붙으면 출발점 (" + robot.spec.home + ") 에 둔 것으로 본다";
    parking_.erase(name);
  }
  traffic_.remove(name);              // 막아 둔 정점 · 차선 · 공용 구간을 놓는다 — 다음 걸음에 넘기기가 이 로봇 주문을 다른 로봇에게 준다
  if (avoid_) avoid_->forget(name);   // 다른 로봇 costmap 의 이 로봇 몸도 뺀다
  std::printf("[dispatcher] %s: 치움 — 막아 둔 자리를 풀었다\n", name.c_str());
  return {};
}

void DispatcherNode::reset_robot(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (auto it = robots_.find(name); it != robots_.end()) it->second.state = "waiting", it->second.next_try = 0.0;
}

void DispatcherNode::setup(const Robot& robot, std::uint64_t app) {
  const std::string name = robot.spec.name;
  const std::string folder = artifacts_ + "/maps/" + mission_.map;
  const auto& graph = traffic_.graph();
  const int home = graph.find(robot.spec.home);
  if (home < 0) throw std::runtime_error("graph 에 출발점 " + robot.spec.home + " 이 없다");
  // 아래 서비스는 이 로봇의 map_catalog 에게만 — 이름이 아니라 App id 로: 같은 이름의 옛 App (꺼지는 중) 이 함께 붙어 있으면
  //   이름으로 부른 지도가 그 App 으로 가고, 새 App 은 지도 없이 SLAM 으로 남았다
  const auto to = srf_engine::net::app_id(app);
  const auto put = [&](const std::string& file, const std::vector<std::uint8_t>& data) {
    for (std::size_t offset = 0; offset == 0 || offset < data.size(); offset += kChunk) {
      const std::size_t size = std::min(kChunk, data.size() - offset);
      srf_engine::Json request = srf_engine::Json::object();
      request["name"] = mission_.map, request["file"] = file, request["offset"] = static_cast<double>(offset);
      request["data"] = srf_engine::base64::encode(data.data() + offset, size);
      request["last"] = offset + size >= data.size();
      const auto reply = context().services().call<srf_engine::msgs::String, srf_engine::msgs::String>("map_catalog/put_map_file", srf_engine::msgs::String{request.dump()}, to);
      const auto parsed = srf_engine::Json::parse(reply.data);
      if (!parsed || !(*parsed)["ok"].as_bool()) throw std::runtime_error(file + " 넣기 실패: " + reply.data);
      if (offset + size >= data.size()) break;
    }
  };
  for (const char* file : {"map.yaml", "map.pgm", "map.id"}) put(file, read_file(folder + "/" + file));
  const std::string markers = robot_markers(graph.vertices()[static_cast<std::size_t>(home)], robot.spec.yaw, graph.vertices());
  put("markers.yaml", std::vector<std::uint8_t>(markers.begin(), markers.end()));
  srf_map::LoadMapRequest load;
  load.map_url = mission_.map;  // 지도 · localization · start 마커 → initialpose
  const auto loaded = context().services().call<srf_map::LoadMapRequest, srf_map::LoadMapResponse>("map_catalog/load_map", load, to);
  if (loaded.result != srf_map::LoadMapResponse::RESULT_SUCCESS) throw std::runtime_error("load_map 실패 (result " + std::to_string(loaded.result) + ")");
}

std::vector<fleet::Job> DispatcherNode::due_jobs_locked() {
  std::vector<fleet::Job> due;
  if (!run_ || run_->finished) return due;
  const double t = now_mission() - run_->start;
  for (const auto& job : run_->plan.jobs) {
    if (run_->sent.count(job.order) != 0 || run_->pending.count(job.order) != 0 || t + 1e-9 < job.release) continue;
    run_->sent[job.order] = t;  // 보낸 것으로 적어 둔다 (못 넘기면 지운다)
    due.push_back(job);
  }
  return due;
}

bool DispatcherNode::has_order_locked(const std::string& name) const {
  if (!run_ || run_->finished) return false;
  for (const auto& job : run_->plan.jobs) {
    if (job.robot == name && run_->arrived.count(job.order) == 0 && run_->pending.count(job.order) == 0) return true;
  }
  return false;
}

void DispatcherNode::orphan_locked(const std::string& name) {
  if (!run_ || run_->finished) return;
  parking_.erase(name);
  for (const auto& job : run_->plan.jobs) {
    if (job.robot != name || run_->arrived.count(job.order) != 0 || run_->pending.count(job.order) != 0) continue;
    run_->sent.erase(job.order);  // 받을 로봇이 정해지면 다시 보낸다 (교통 관제 hold 가 이 로봇의 경로 · 도착 콜백을 버렸다)
    run_->pending[job.order] = "받을 로봇을 찾는 중";
    std::printf("[dispatcher] %s 연결 끊김 — %s (→ %s) 를 받을 로봇을 찾는다\n", name.c_str(), job.order.c_str(), job.goal.c_str());
  }
}

void DispatcherNode::hand_over_locked() {
  if (!run_ || run_->finished || run_->pending.empty()) return;
  const auto traffic = traffic_.status();
  const auto& graph = traffic_.graph();
  const double t = now_mission() - run_->start;
  for (auto& job : run_->plan.jobs) {
    const auto it = run_->pending.find(job.order);
    if (it == run_->pending.end()) continue;
    if (run_->arrived.count(job.order) != 0) {  // 끊기기 바로 전에 닿았다
      run_->pending.erase(it);
      continue;
    }
    // 받을 로봇: 붙어 있고 준비됐고, 정점에 서 있고 (가는 중 · 그래프 밖이 아니다), 맡은 주문이 없다. 그중 목적지까지 그래프 거리가 가장 짧은 것
    //   shortcut: 서 있는 로봇만 본다 — 가는 중인 로봇이 끝낸 뒤 받는 편이 더 빠를 때도 기다리지 않고 서 있는 로봇에게 준다 (끝나는 시각 예측은 안 한다)
    std::string best, blocked, busy;
    double best_distance = std::numeric_limits<double>::infinity();
    for (const auto& [name, robot] : robots_) {
      if (robot.lost || robot.state != "ready") continue;
      const std::string at = traffic[name]["at"].as_string();
      if (at.empty() || traffic_.driving(name) || has_order_locked(name)) {
        busy = name;
        continue;
      }
      if (const auto why = traffic_.lost_block(name, job.goal); !why.empty()) {
        blocked = why;
        continue;
      }
      const double distance = graph.distance(graph.find(at), graph.find(job.goal));
      if (distance < best_distance) best = name, best_distance = distance;
    }
    if (best.empty()) {
      it->second = !blocked.empty() ? blocked + " — 다시 붙거나 다른 로봇이 설 때까지 기다린다"
                   : !busy.empty()  ? "다른 로봇이 모두 주문을 하는 중 — 하나가 서면 넘긴다"
                                    : "붙어 있는 로봇이 없다";
      continue;
    }
    const std::string from = job.robot;
    job.robot = best;
    run_->pending.erase(it);
    parking_.erase(best);
    if (best == from) {
      std::printf("[dispatcher] +%.1f 초 %s: 다시 붙은 %s 가 이어간다\n", t, job.order.c_str(), best.c_str());
    } else {
      run_->handed[job.order] = {from, best, t};
      if (const auto f = robots_.find(from); f != robots_.end() && !f->second.lost) parking_.insert(from);  // 새 App 으로 다시 켜진 로봇 (지도부터): 서면 출발점으로
      std::printf("[dispatcher] +%.1f 초 %s (→ %s): 연결 끊긴 %s 대신 %s 에게 넘김 (%.2f m)\n", t, job.order.c_str(), job.goal.c_str(), from.c_str(), best.c_str(), best_distance);
    }
  }
}

std::vector<std::pair<std::string, std::string>> DispatcherNode::parking_locked() {
  std::vector<std::pair<std::string, std::string>> out;
  if (parking_.empty()) return out;
  const auto traffic = traffic_.status();
  for (auto it = parking_.begin(); it != parking_.end();) {
    const auto& robot = robots_.at(*it);
    const std::string at = traffic[*it]["at"].as_string();
    if (has_order_locked(*it)) {  // 다시 주문을 받았다
      it = parking_.erase(it);
      continue;
    }
    if (robot.lost || robot.state != "ready" || at.empty() || traffic_.driving(*it)) {  // 끊김 · 그래프 밖 · 가는 중 (끊긴 차선 끝으로): 서면 다시 본다
      ++it;  // (가는 중이면 at 은 떠난 정점이다 — 출발점을 떠나는 중인데 "이미 출발점" 으로 보지 않게 먼저 거른다)
      continue;
    }
    if (at == robot.spec.home) {  // 이미 출발점에 섰다
      it = parking_.erase(it);
      continue;
    }
    out.emplace_back(*it, robot.spec.home);
    it = parking_.erase(it);
  }
  return out;
}

void DispatcherNode::release(const fleet::Job& job) {  // 잠금 밖: 교통 관제가 도착 콜백을 바로 부를 수 있다
  const std::string order = job.order;
  const bool ok = traffic_.assign(job.robot, job.goal, order, [this, order] {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!run_ || run_->arrived.count(order) != 0) return;
    run_->arrived[order] = now_mission() - run_->start;
    run_->pending.erase(order);  // 끊기기 바로 전에 닿았다 (넘기지 않는다)
    std::printf("[dispatcher] %s 도착 +%.1f 초\n", order.c_str(), run_->arrived[order]);
    if (run_->arrived.size() == run_->plan.jobs.size()) finish_run_locked();
  });
  std::lock_guard<std::mutex> lock(mutex_);
  if (!run_) return;
  if (!ok) {
    run_->sent.erase(order);  // 다음 걸음에 다시
    return;
  }
  std::printf("[dispatcher] +%.1f 초 %s 전송 %s → %s\n", run_->sent[order], order.c_str(), job.robot.c_str(), job.goal.c_str());
}

void DispatcherNode::finish_run_locked() {
  run_->finished = true;
  double last = 0.0, first = 1e9;
  for (const auto& [order, at] : run_->arrived) last = std::max(last, at), first = std::min(first, at);
  srf_engine::Json result = srf_engine::Json::object();
  result["plan"] = run_->plan.to_json();
  srf_engine::Json sent = srf_engine::Json::object(), arrived = srf_engine::Json::object();
  for (const auto& [order, at] : run_->sent) sent[order] = at;
  for (const auto& [order, at] : run_->arrived) arrived[order] = at;
  result["sent"] = std::move(sent);
  result["arrived"] = std::move(arrived);
  srf_engine::Json handed = srf_engine::Json::object();
  for (const auto& [order, h] : run_->handed) {
    srf_engine::Json row = srf_engine::Json::object();
    row["from"] = h.from, row["to"] = h.to, row["at"] = h.at;
    handed[order] = std::move(row);
  }
  result["handed"] = std::move(handed);
  result["last"] = last;
  result["spread"] = last - first;
  try {
    std::filesystem::create_directories(run_->folder);
    std::ofstream(run_->folder + "/result.json") << result.dump() << "\n";
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[dispatcher] 기록 실패: %s\n", error.what());
  }
  std::printf("[dispatcher] 미션 끝: 마지막 완료 +%.1f 초 (편차 %.1f 초) → %s\n", last, last - first, run_->folder.c_str());
}

void DispatcherNode::loop() {
  while (!stop_) {
    std::map<std::string, std::uint64_t> connected;  // 이름 → App id
    std::set<std::uint64_t> alive;
    if (const auto* network = context().peer_network()) {
      for (const auto& peer : network->peers()) connected[peer.name] = peer.id, alive.insert(peer.id);
    }
    std::vector<std::string> gone, back;
    std::vector<std::pair<std::string, std::string>> park;
    std::vector<std::pair<std::string, std::uint64_t>> todo;
    std::vector<fleet::Job> due;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double t = now_wall();
      for (auto& [name, robot] : robots_) {
        const auto here = connected.find(name);
        const bool same = alive.count(robot.app) != 0;  // 지도를 넣은 그 App 이 붙어 있다
        if (here == connected.end() || (robot.state == "ready" && !same)) {  // 같은 이름의 다른 App 만 있다 (다시 켜졌다) = 그 App 은 끊겼다
          if (robot.state != "waiting") robot.state = "waiting", robot.detail = "연결 끊김", robot.lost = true, gone.push_back(name);
          continue;
        }
        if (robot.lost && same) {  // 같은 App: 연결만 끊겼다 — 지도를 다시 넣지 않는다 (넣으면 위치가 출발점으로 튄다)
          robot.lost = false, robot.cleared = false, robot.state = "ready", robot.detail = "다시 붙음 — 끊긴 자리에서 이어간다", back.push_back(name);
          continue;
        }
        robot.lost = false, robot.cleared = false;
        if ((robot.state == "waiting" || robot.state == "error") && t >= robot.next_try) robot.state = "map", todo.emplace_back(name, same ? robot.app : here->second);
      }
      for (const auto& name : gone) orphan_locked(name);  // 미션은 멈추지 않는다: 닿지 않은 주문을 넘길 주문으로
    }
    for (const auto& name : gone) traffic_.hold(name);  // 멈춰 선 자리를 다른 로봇이 피하게 (예약을 그대로 둔다)
    std::vector<std::string> resumed;
    for (const auto& name : back) {
      if (traffic_.resume(name)) {
        resumed.push_back(name);
        continue;
      }
      std::lock_guard<std::mutex> lock(mutex_);  // 막아 둔 자리가 없다 (정점에 선 적이 없다): 처음처럼 지도부터
      robots_[name].state = "waiting", robots_[name].next_try = 0.0;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto& name : resumed) {
        if (!run_) break;
        // 아직 못 넘긴 자기 주문은 바로 돌려준다: 끊긴 차선 끝으로 가는 동안은 "서 있는 로봇" 이 아니라 hand_over 가 다른 로봇에게 주고,
        //   그러면 이 로봇이 주문 없이 순환로에 남아 그 로봇의 길을 막는다 (보내기는 차선 끝에 선 뒤 due_jobs 가 다시 해 본다)
        for (const auto& job : run_->plan.jobs) {
          if (job.robot == name && run_->pending.erase(job.order) != 0) std::printf("[dispatcher] %s: 다시 붙은 %s 가 이어간다\n", job.order.c_str(), name.c_str());
        }
        bool gave = false;  // 주문을 넘긴 로봇: 끊긴 차선 끝에 서면 출발점으로
        for (const auto& [order, h] : run_->handed) gave = gave || h.from == name;
        if (gave && !has_order_locked(name)) parking_.insert(name);
      }
      hand_over_locked();  // hold 뒤에 — 막힌 길 검사가 방금 끊긴 로봇을 본다
      due = due_jobs_locked();
      park = parking_locked();
    }
    for (const auto& job : due) release(job);
    for (const auto& [name, home] : park) {
      if (traffic_.assign(name, home, "출발점으로", nullptr)) {
        std::printf("[dispatcher] %s: 주문을 넘겼다 — 출발점 %s 으로 돌려보낸다\n", name.c_str(), home.c_str());
      } else {
        std::lock_guard<std::mutex> lock(mutex_);
        parking_.insert(name);  // 다음 걸음에 다시
      }
    }
    for (const auto& [name, app] : todo) {  // 지도 배포 · 불러오기 (잠금 밖 — 서비스 호출이 몇 초 걸린다)
      traffic_.remove(name);  // 새 App (다시 켜졌다): 막아 둔 자리를 놓고 출발점부터 (로봇이 출발점에 없으면 위치가 틀린다 — 사람이 옮긴다)
      Robot copy;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        copy = robots_[name];
      }
      std::string error;
      try {
        setup(copy, app);
      } catch (const std::exception& e) {
        error = e.what();
      }
      if (error.empty()) traffic_.place(name, copy.spec.home);
      std::lock_guard<std::mutex> lock(mutex_);
      auto& robot = robots_[name];
      robot.state = error.empty() ? "ready" : "error";
      if (error.empty()) robot.app = app;
      robot.detail = error.empty() ? "공유 지도 " + mission_.map + " · 출발점 " + copy.spec.home : error;
      robot.next_try = now_wall() + 5.0;
      std::printf("[dispatcher] %s: %s\n", name.c_str(), robot.detail.c_str());
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }
}

srf_engine::Json DispatcherNode::status() const {
  srf_engine::Json out = srf_engine::Json::object();
  const auto traffic = traffic_.status();
  std::lock_guard<std::mutex> lock(mutex_);
  srf_engine::Json robots = srf_engine::Json::array();
  for (const auto& spec : mission_.robots) {
    const auto& robot = robots_.at(spec.name);
    srf_engine::Json r = srf_engine::Json::object();
    r["key"] = spec.key, r["name"] = spec.name, r["home"] = spec.home, r["state"] = robot.state, r["detail"] = robot.detail;
    r["lost"] = robot.lost;
    r["cleared"] = robot.cleared;
    r["traffic"] = traffic[spec.name];
    robots.push(std::move(r));
  }
  out["robots"] = std::move(robots);
  out["map"] = mission_.map;
  if (run_) {
    srf_engine::Json run = srf_engine::Json::object();
    run["plan"] = run_->plan.to_json();
    run["elapsed"] = run_->finished ? 0.0 : now_mission() - run_->start;
    run["finished"] = run_->finished;
    srf_engine::Json sent = srf_engine::Json::object(), arrived = srf_engine::Json::object();
    for (const auto& [order, at] : run_->sent) sent[order] = at;
    for (const auto& [order, at] : run_->arrived) arrived[order] = at;
    run["sent"] = std::move(sent);
    run["arrived"] = std::move(arrived);
    srf_engine::Json pending = srf_engine::Json::object(), handed = srf_engine::Json::object();
    for (const auto& [order, why] : run_->pending) pending[order] = why;
    for (const auto& [order, h] : run_->handed) {
      srf_engine::Json row = srf_engine::Json::object();
      row["from"] = h.from, row["to"] = h.to, row["at"] = h.at;
      handed[order] = std::move(row);
    }
    run["pending"] = std::move(pending);
    run["handed"] = std::move(handed);
    run["folder"] = run_->folder;
    out["run"] = std::move(run);
  }
  return out;
}

}  // namespace multi_control
