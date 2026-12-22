#include "nodes/dispatcher/dispatcher_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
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

DispatcherNode::DispatcherNode(srf_engine::Context& context, TrafficSchedulerNode& traffic, fleet::Mission mission, std::string artifacts)
    : Node(context, "dispatcher"), traffic_(traffic), mission_(std::move(mission)), artifacts_(std::move(artifacts)) {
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
  }
  Run r;
  r.plan = std::move(plan);
  r.start = now_mission();
  char stamp[32];
  const std::time_t t = std::time(nullptr);
  std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&t));
  r.folder = artifacts_ + "/runs/" + std::string(stamp) + "_" + policy;
  run_ = std::move(r);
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
  }
  traffic_.cancel_all();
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
    if (run_->sent.count(job.order) != 0 || t + 1e-9 < job.release) continue;
    run_->sent[job.order] = t;  // 보낸 것으로 적어 둔다 (못 넘기면 지운다)
    due.push_back(job);
  }
  return due;
}

void DispatcherNode::release(const fleet::Job& job) {  // 잠금 밖: 교통 관제가 도착 콜백을 바로 부를 수 있다
  const std::string order = job.order;
  const bool ok = traffic_.assign(job.robot, job.goal, order, [this, order] {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!run_ || run_->arrived.count(order) != 0) return;
    run_->arrived[order] = now_mission() - run_->start;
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
          robot.lost = false, robot.state = "ready", robot.detail = "다시 붙음 — 끊긴 자리에서 이어간다", back.push_back(name);
          continue;
        }
        robot.lost = false;
        if ((robot.state == "waiting" || robot.state == "error") && t >= robot.next_try) robot.state = "map", todo.emplace_back(name, same ? robot.app : here->second);
      }
      due = due_jobs_locked();
      if (!gone.empty() && run_ && !run_->finished) run_->finished = true;  // 미션 중에 로봇이 빠지면 멈춘다
    }
    for (const auto& name : gone) traffic_.hold(name);  // 멈춰 선 자리를 다른 로봇이 피하게 (예약을 그대로 둔다)
    for (const auto& name : back) {
      if (traffic_.resume(name)) continue;
      std::lock_guard<std::mutex> lock(mutex_);  // 막아 둔 자리가 없다 (정점에 선 적이 없다): 처음처럼 지도부터
      robots_[name].state = "waiting", robots_[name].next_try = 0.0;
    }
    for (const auto& job : due) release(job);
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
    run["folder"] = run_->folder;
    out["run"] = std::move(run);
  }
  return out;
}

}  // namespace multi_control
