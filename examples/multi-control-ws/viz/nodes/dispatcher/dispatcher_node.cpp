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
#include <sstream>
#include <utility>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_map/map_srv.hpp"

namespace multi_control {

namespace {
std::vector<std::uint8_t> read_file(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.dispatcher.cannot_read")) + ": " + path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

// 로봇마다의 markers.yaml: 출발점 = start 마커 (map_catalog 가 불러온 뒤 initialpose 로 알린다) + 목적지 G1 ~ G4 (그래프의 goal 정점 — 레슨 경기장의 G 표지)
//   목적지는 어느 로봇이든 갈 수 있어 모든 로봇 지도에 같은 넷을 찍는다
std::string robot_markers(const fleet::Vertex& home, double yaw, const std::vector<fleet::Vertex>& vertices) {
  std::ostringstream out;
  out << "# srf map markers (map_marker): start and goals of this robot, written by the dispatcher of viz\n"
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

srf_engine::Json texts(const std::map<std::string, std::string>& values) {
  srf_engine::Json out = srf_engine::Json::object();
  for (const auto& [key, text] : values) out[key] = text;
  return out;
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
  // 교통 관제는 실패한 구간을 1 초 뒤 다시 보낸다. 로봇은 걸린 동안 0.5 초마다 알린다: 그때마다 버린다
  e_stop_sub_ = subscribe<srf_engine::msgs::Bool>("hardware/e_stop", [this](const srf_engine::msgs::Bool& message) {
    if (message.data && robots_.count(srf_engine::net::app_name(srf_engine::net::message_origin().id)) != 0) traffic_.halt();  // robots_ 의 이름은 만든 뒤 바뀌지 않는다
  }, srf_engine::QoS{32, srf_engine::Durability::TransientLocal});  // 로봇 모두가 한 토픽에 낸다
  create_services();
  thread_ = std::thread([this] { loop(); });  // 맨 끝: 위에서 예외가 나면 도는 스레드가 남지 않게
}

void DispatcherNode::create_services() {
  namespace msgs = srf_engine::msgs;
  using srf_engine::Json;
  const auto read = [](const msgs::String& request) {
    const auto parsed = Json::parse(request.data);
    if (!parsed || !parsed->is_object()) throw std::invalid_argument(srf_engine::i18n::english("multi-control-ws.dispatcher.the_request_is_not_json"));  // 못 읽은 것으로 로봇을 보내지 않는다
    const Json& params = *parsed;
    return std::pair(params["policy"].as_string("reassign"), params["handoff"].as_double(3.0));
  };
  const auto told = [](const std::string& why) { return msgs::TriggerResponse{why.empty(), why}; };
  // 교통 관제가 로봇의 답을 기다리는 동안 막힐 수 있다: 화면이 자주 묻는 것이 이 App 의 다른 서비스를 막지 않게 줄을 따로
  create_service<msgs::TriggerRequest, msgs::String>("dispatcher/status", [this](const msgs::TriggerRequest&) { return msgs::String{status().dump()}; },
                                                     srf_engine::ServiceIntrospection::Contents, srf_engine::CallbackGroup::Reentrant);
  create_service<msgs::String, msgs::String>("dispatcher/plan", [this, read](const msgs::String& request) {
    const auto [policy, handoff] = read(request);
    return msgs::String{plan(policy, handoff).to_json().dump()};
  });
  create_service<msgs::String, msgs::TriggerResponse>("dispatcher/run", [this, read, told](const msgs::String& request) {
    const auto [policy, handoff] = read(request);
    return told(run(policy, handoff));
  });
  create_service<msgs::TriggerRequest, msgs::TriggerResponse>("dispatcher/go_home", [this, told](const msgs::TriggerRequest&) { return told(go_home()); });
  create_service<msgs::TriggerRequest, msgs::TriggerResponse>("dispatcher/stop", [this, told](const msgs::TriggerRequest&) { return told(stop()); });
  create_service<msgs::String, msgs::TriggerResponse>("dispatcher/clear", [this, told](const msgs::String& request) { return told(clear(request.data)); });
}

DispatcherNode::~DispatcherNode() {
  shutdown();  // 멤버보다 먼저: 도는 콜백이 멤버를 쓴다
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
  std::lock_guard<std::mutex> command(commands_);
  fleet::Plan plan;
  try {
    plan = this->plan(policy, handoff);
  } catch (const std::exception& error) {
    return error.what();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (run_ && !run_->finished) return srf_engine::i18n::english("multi-control-ws.dispatcher.a_mission_is_already_running");
  for (const auto& [name, robot] : robots_) {
    if (robot.state != "ready" && robot.state != "waiting") return std::string(srf_engine::i18n::english("multi-control-ws.dispatcher.a_robot_is_not_ready")) + ": " + name;
  }
  const auto traffic = traffic_.status();
  for (const auto& [name, robot] : robots_) {
    if (robot.state == "waiting") continue;  // 안 붙은 로봇은 이번 미션에서 빠졌다 (plan 이 이미 뺐다)
    if (traffic[name]["at"].as_string() != robot.spec.home || !traffic[name]["heading"].as_string().empty())
      return std::string(srf_engine::i18n::english("multi-control-ws.dispatcher.a_robot_is_not_at")) + ": " + name + " → " + robot.spec.home;
  }
  Run r;
  r.plan = std::move(plan);
  r.start = now_mission();
  r.halts = traffic_.halts();
  char stamp[32];
  const std::time_t t = std::time(nullptr);
  std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&t));
  r.folder = artifacts_ + "/runs/" + std::string(stamp) + "_" + policy;
  run_ = std::move(r);
  for (const auto& job : run_->plan.jobs)
    if (robots_.at(job.robot).state == "waiting") run_->lost.insert(job.robot);  // 계획을 세운 뒤 잠그기 전에 끊겼다
  std::puts(srf_engine::i18n::text("multi-control-ws.dispatcher.dispatcher_mission_started_handover_s", policy.c_str(), handoff, mission_.reassign_order.c_str(), run_->plan.owner.c_str()).c_str());
  return {};
}

// 붙어 있는 로봇마다 자기 출발점으로 (교통 관제가 길 · 공용 구간을 나눈다). 미션 중에는 안 된다 — 먼저 정지
std::string DispatcherNode::go_home() {
  std::lock_guard<std::mutex> command(commands_);
  std::vector<std::pair<std::string, std::string>> targets;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (run_ && !run_->finished) return srf_engine::i18n::english("multi-control-ws.dispatcher.a_mission_is_running_stop");
    for (const auto& [name, robot] : robots_)
      if (robot.state == "ready") targets.emplace_back(name, robot.spec.home);
  }
  if (targets.empty()) return srf_engine::i18n::english("multi-control-ws.dispatcher.no_robot_is_ready");
  std::string failed;
  for (const auto& [name, home] : targets) {
    const bool ok = traffic_.assign(name, home, "home:" + name, [name] { std::puts(srf_engine::i18n::text("multi-control-ws.dispatcher.dispatcher_at_its_start", name.c_str()).c_str()); });
    if (!ok) failed += (failed.empty() ? "" : ", ") + name;
    else std::puts(srf_engine::i18n::text("multi-control-ws.dispatcher.dispatcher_its_start", name.c_str(), home.c_str()).c_str());
  }
  return failed.empty() ? std::string{} : std::string(srf_engine::i18n::english("multi-control-ws.common.not_sent_home")) + ": " + failed;
}

std::string DispatcherNode::stop() {
  std::lock_guard<std::mutex> command(commands_);  // 보내던 것이 끝난 뒤에: 멈춘 다음 나머지 로봇이 떠나지 않게
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (run_ && !run_->finished) run_->finished = true;
  }
  const std::string failed = traffic_.cancel_all();
  return failed.empty() ? std::string{} : std::string(srf_engine::i18n::english("multi-control-ws.fleet.not_stopped")) + ": " + failed;
}

std::string DispatcherNode::clear(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = robots_.find(name);
  if (it == robots_.end() || it->second.state != "waiting") return std::string(srf_engine::i18n::english("multi-control-ws.dispatcher.only_a_disconnected_app_can")) + ": " + name;
  it->second.app = 0;  // 같은 App 이 다시 붙어도 지도부터: 사람이 옮겼으니 있던 자리에 없다
  it->second.detail = srf_engine::i18n::english("multi-control-ws.dispatcher.taken_away_put_it_at");
  traffic_.remove(name);
  return {};
}

void DispatcherNode::reset_robot(const std::string& name) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (auto it = robots_.find(name); it != robots_.end()) it->second.state = "waiting", it->second.next_try = 0.0, it->second.app = 0;
}

void DispatcherNode::setup(Robot& robot) {
  const std::string name = robot.spec.name;
  const std::string folder = artifacts_ + "/maps/" + mission_.map;
  const auto& graph = traffic_.graph();
  const int home = graph.find(robot.spec.home);
  if (home < 0) throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.dispatcher.the_graph_has_no_such")) + ": " + robot.spec.home);
  const auto to = srf_engine::net::app_named(name);  // 아래 서비스는 이 로봇의 map_catalog 에게만
  const auto put = [&](const std::string& file, std::vector<std::uint8_t> data) {
    const auto reply = context().services().call<srf_map::PutMapFileRequest, srf_map::PutMapFileResponse>("map_catalog/put_map_file", {mission_.map, file, std::move(data)}, to);
    if (!reply.result) throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.dispatcher.the_robot_did_not_take")) + ": " + file + " (" + reply.message + ")");
  };
  traffic_.cancel_goals(name);  // 치웠다가 돌아온 같은 App 은 옛 목표를 갖고 있다: 출발점에 놓자마자 떠나지 않게
  for (const char* file : {"map.yaml", "map.pgm", "map.id"}) put(file, read_file(folder + "/" + file));
  const std::string markers = robot_markers(graph.vertices()[static_cast<std::size_t>(home)], robot.spec.yaw, graph.vertices());
  put("markers.yaml", std::vector<std::uint8_t>(markers.begin(), markers.end()));
  srf_map::LoadMapRequest load;
  load.map_url = mission_.map;  // 지도 · localization · start 마커 → initialpose
  const auto loaded = context().services().call<srf_map::LoadMapRequest, srf_map::LoadMapResponse>("map_catalog/load_map", load, to);
  if (loaded.result != srf_map::LoadMapResponse::RESULT_SUCCESS) throw std::runtime_error(std::string(srf_engine::i18n::english("multi-control-ws.dispatcher.the_robot_did_not_load")) + ": " + std::to_string(loaded.result));
}

// 자리를 잡기 전에 찍힌 장애물은 벽 뒤에 있으면 라이다가 닿지 않아 남고, 지도에 없는 벽으로 길을 막는다
//   카메라로 쌓은 3D 지도부터: costmap 은 그것을 읽어 다시 채운다. 불러온 지도는 둘 다 남는다
void DispatcherNode::forget_obstacles(const std::string& name) {
  for (const char* service : {"point_cloud_reconstruction/reset", "global_costmap/clear_entirely_global_costmap"}) try {
      const auto reply = context().services().call<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>(service, {}, srf_engine::net::app_named(name));
      if (!reply.success) throw std::runtime_error(reply.message);
    } catch (const std::exception& error) {
      logger().warn("%s: %s: %s", name.c_str(), service, error.what());
    }
}

std::vector<fleet::Job> DispatcherNode::due_jobs_locked() {
  std::vector<fleet::Job> due;
  if (run_ && run_->halts != traffic_.halts()) run_->finished = true;
  if (!run_ || run_->finished) return due;
  hand_over_locked();
  const double t = now_mission() - run_->start;
  for (const auto& job : run_->plan.jobs) {
    if (run_->sent.count(job.order) != 0 || run_->lost.count(job.robot) != 0 || t + 1e-9 < job.release) continue;
    run_->sent[job.order] = t;  // 보낸 것으로 적어 둔다 (못 넘기면 지운다)
    due.push_back(job);
  }
  return due;
}

// 받을 로봇: 이 미션에서 끊긴 적이 없고, 제 주문을 다 끝내고 선 로봇 중 목적지에 가장 가까운 로봇. 없으면 다음 걸음에 다시 찾는다
//   길이 막혔으면 받지 않는다: 순환로에 들어가 기다리면 다른 로봇의 길까지 막는다
//   shortcut: 서 있는 로봇만 본다. 곧 끝날 로봇이 더 가까워도 기다리지 않는다
void DispatcherNode::hand_over_locked() {
  run_->waiting.clear();
  if (run_->lost.empty()) return;
  const auto& graph = traffic_.graph();
  const auto traffic = traffic_.status();
  std::set<std::string> still = run_->lost;  // 이 미션에서 더 움직이지 않는 로봇: 끊겼거나, 처음부터 빠졌다 (그 자리도 막혀 있을 수 있다)
  for (const auto& [name, robot] : robots_)
    if (std::none_of(run_->plan.jobs.begin(), run_->plan.jobs.end(), [&name](const auto& job) { return job.robot == name; })) still.insert(name);
  for (auto& job : run_->plan.jobs) {
    if (run_->lost.count(job.robot) == 0 || run_->arrived.count(job.order) != 0) continue;
    std::string best;
    double nearest = std::numeric_limits<double>::infinity();
    bool blocked = false;
    for (const auto& [name, robot] : robots_) {
      std::size_t orders = 0, arrived = 0;
      for (const auto& other : run_->plan.jobs)
        if (other.robot == name) ++orders, arrived += run_->arrived.count(other.order);
      if (robot.state != "ready" || run_->lost.count(name) != 0 || orders == 0 || arrived != orders) continue;
      if (traffic_.blocked(name, job.goal, still)) {
        blocked = true;
        continue;
      }
      const double distance = graph.distance(graph.find(traffic[name]["at"].as_string()), graph.find(job.goal));
      if (distance < nearest) best = name, nearest = distance;
    }
    if (best.empty()) {
      run_->waiting[job.order] = blocked ? srf_engine::i18n::english("multi-control-ws.dispatcher.a_disconnected_app_is_in") : srf_engine::i18n::english("multi-control-ws.dispatcher.waits_for_an_app_that");
      continue;
    }
    std::puts(srf_engine::i18n::text("multi-control-ws.dispatcher.dispatcher_handed_over", job.order.c_str(), job.robot.c_str(), best.c_str()).c_str());
    run_->handed[job.order] = std::exchange(job.robot, best);
    run_->sent.erase(job.order);
  }
}

void DispatcherNode::release(const fleet::Job& job) {  // 잠금 밖: 교통 관제가 도착 콜백을 바로 부를 수 있다
  const std::string order = job.order;
  const bool ok = traffic_.assign(job.robot, job.goal, order, [this, order] {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!run_ || run_->arrived.count(order) != 0) return;
    run_->arrived[order] = now_mission() - run_->start;
    std::puts(srf_engine::i18n::text("multi-control-ws.dispatcher.dispatcher_arrived_s", order.c_str(), run_->arrived[order]).c_str());
    if (run_->arrived.size() == run_->plan.jobs.size()) finish_run_locked();
  });
  std::lock_guard<std::mutex> lock(mutex_);
  if (!run_) return;
  if (!ok) {
    run_->sent.erase(order);  // 다음 걸음에 다시
    return;
  }
  std::puts(srf_engine::i18n::text("multi-control-ws.dispatcher.dispatcher_sent_s", order.c_str(), run_->sent[order], job.robot.c_str(), job.goal.c_str()).c_str());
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
  result["handed"] = texts(run_->handed);
  result["last"] = last;
  result["spread"] = last - first;
  try {
    std::filesystem::create_directories(run_->folder);
    std::ofstream(run_->folder + "/result.json") << result.dump() << "\n";
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", srf_engine::i18n::text("multi-control-ws.dispatcher.dispatcher_the_record_was_not", error.what()).c_str());
  }
  std::puts(srf_engine::i18n::text("multi-control-ws.dispatcher.dispatcher_mission_done_last_arrival", last, last - first, run_->folder.c_str()).c_str());
}

void DispatcherNode::loop() {
  while (!stop_) {
    std::map<std::string, std::uint64_t> connected;  // 이름 → App id
    if (const auto* network = context().peer_network()) {
      for (const auto& peer : network->peers()) connected[peer.name] = peer.id;
    }
    std::vector<std::string> todo, gone, clear;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double t = now_wall();
      for (auto& [name, robot] : robots_) {
        const auto app = connected.find(name);
        const bool here = app != connected.end() && (robot.state != "ready" || robot.app == app->second);  // 그새 다시 켠 것도 끊긴 것이다
        if (!here) {
          if (robot.state != "waiting") robot.state = "waiting", robot.detail = srf_engine::i18n::english("multi-control-ws.dispatcher.the_robot_disconnected"), gone.push_back(name);
          robot.clear_at.clear();
          continue;
        }
        if (!robot.clear_at.empty() && t >= robot.clear_at.front()) robot.clear_at.erase(robot.clear_at.begin()), clear.push_back(name);
        if (robot.state == "waiting" && robot.app == app->second) {  // 연결만 끊겼던 로봇: 지도도 제 자리도 알고 있다 (지도를 다시 넣으면 출발점에 있는 줄 안다)
          robot.state = "ready", robot.detail = srf_engine::i18n::english("multi-control-ws.dispatcher.connected_again_where_it_is");
          continue;
        }
        if ((robot.state == "waiting" || robot.state == "error") && t >= robot.next_try) robot.state = "map", todo.push_back(name);
      }
      if (run_ && !run_->finished) run_->lost.insert(gone.begin(), gone.end());  // 미션은 이어진다: 남은 주문은 다른 로봇이 받는다
    }
    for (const auto& name : gone) traffic_.disconnected(name);
    {
      std::lock_guard<std::mutex> command(commands_);
      std::vector<fleet::Job> due;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        due = due_jobs_locked();
      }
      for (const auto& job : due) release(job);
    }
    for (const auto& name : clear) forget_obstacles(name);
    for (const auto& name : todo) {  // 지도 배포 · 불러오기 (잠금 밖 — 서비스 호출이 몇 초 걸린다)
      Robot copy;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        copy = robots_[name];
      }
      std::string error;
      try {
        setup(copy);
      } catch (const std::exception& e) {
        error = e.what();
      }
      if (error.empty()) traffic_.place(name, copy.spec.home);
      std::lock_guard<std::mutex> lock(mutex_);
      auto& robot = robots_[name];
      robot.state = error.empty() ? "ready" : "error";
      robot.detail = error.empty() ? std::string(srf_engine::i18n::english("multi-control-ws.dispatcher.shared_map_and_start")) + ": " + mission_.map + " · " + copy.spec.home : error;
      robot.next_try = now_wall() + 5.0;
      if (error.empty()) robot.app = connected.at(name);
      if (error.empty()) robot.clear_at = {now_wall() + 1.0, now_wall() + 2.0, now_wall() + 4.0};  // 자리를 잡는 데 걸리는 시간이 저마다 다르다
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
    run["waiting"] = texts(run_->waiting);
    run["handed"] = texts(run_->handed);
    run["folder"] = run_->folder;
    out["run"] = std::move(run);
  }
  return out;
}

}  // namespace multi_control
