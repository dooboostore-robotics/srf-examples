// 집기 시험: 떠 있는 앱 (원래 recycling-ws 시뮬레이터 · rl_recycling) 에 붙어, seed 마다 같은 자리에 물건 하나를 놓고 다가가기 · 3D 접근 · 집기 스킬을 차례로 시킨다.
//   rl_recycling_trial --server 127.0.0.1:9700 [--from 2000] [--count 30] [--out result.csv] [--pick on|off] [--nav on|off] [--descend-speed 0.08]
//   --detector HOST:PORT: object-detector 에도 직접 붙는다. 앱이 중계하지 않을 때 (원본 recycling-ws) 마커 · lock on 이 이 길로 온다
//   --watch FILE: 집는 동안 온 것 (손끝 · 관절 · object_detector/shapes · 진실값) 을 시각과 함께 JSON 줄로. --nudge-before S: --nudge 를 내려가기 전에 하고 S 초 본다. --nudge M: 내려가는 가운데 물건을 옆으로 M 옮긴다
//   --watch-cloud: --watch 에 몸 둘레의 깊이 점도 (크다)
//   --images DIR: --watch 와 함께, 내리는 동안의 손목 색 영상 (jpg)
//   --mission: 물건 하나 대신 미션을 처음부터 끝까지. --items N (3) · --obstacles N (-1 = seed 대로 1~3)
//     --skill '[{"skill":"goto","marker":"search_12"}]': 미션 대신 이 스킬들을 차례로 · --set "노드/이름=true|false|수;…": 시작 전에 매개변수를 바꾼다 (하나씩 꺼 보며 가를 때) · --boxes "언제,x,y,yaw[,언제까지];…": 시작 뒤 그 초에 상자를 놓고 치운다 · --start "x,y,yaw": 처음 자리 말고 여기서 시작 (걸린 자리를 되살릴 때)
// 집기의 성공 = 스킬이 끝났을 때 진실값에서 그 물건이 held: 첫 내리기로 쥔 것과 다시 내려가 쥔 것을 따로 센다. 못 잰 판 (비우기 · 되돌리기가 안 됐다) 은 분모에서 뺀다.
// 시간은 로봇 시간 (시뮬 시각) 이다
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <sstream>
#include <map>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>

#include "nodes/mission/mission_manager_node.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
using srf_engine::Json;
using srf_engine::msgs::String;
using Client = srf_engine::ActionClient<String, String, String>;

void wait(double seconds) { std::this_thread::sleep_for(std::chrono::duration<double>(seconds)); }
double rounded(double v) { return std::round(v * 1e4) / 1e4; }
Json pose_json(double x, double y, double yaw) {
  Json out = Json::array();
  for (const double v : {x, y, yaw}) out.push(rounded(v));
  return out;
}

class Trial final : public srf_engine::Node {
 public:
  explicit Trial(srf_engine::Context& context) : Node(context, "pick_trial"), listener_(buffer_, *this), skills_(context, "recycle") {
    subscribe<String>("recycling/truth", [this](const String& m) {
      auto json = Json::parse(m.data);
      if (!json) return;
      std::lock_guard<std::mutex> lock(mutex_);
      truth_ = std::move(*json);
      ++truths_;
      record("truth", truth_);
    });
    subscribe<srf_engine::msgs::PoseStamped>("recycling/truth_pose", [this](const srf_engine::msgs::PoseStamped& m) {
      stamp_ = m.header.stamp;
      std::lock_guard<std::mutex> lock(mutex_);
      if (!watch_.is_open()) return;
      Json pose = Json::object();
      pose["x"] = m.pose.position.x, pose["y"] = m.pose.position.y, pose["yaw"] = srf_engine::math::yaw_of(m.pose.orientation);
      record("robot", pose);
    });
    subscribe<srf_engine::msgs::Image>("camera/color/image_raw", [this](const srf_engine::msgs::Image& m) {  // --images: 내리는 동안 손끝 높이 1 cm 마다 한 장
      std::lock_guard<std::mutex> lock(mutex_);
      const int cm = static_cast<int>(std::floor(tip_z_ * 100.0));
      if (images_.empty() || !watch_.is_open() || cm > 14 || cm == image_cm_ || m.encoding != "jpeg") return;  // 시뮬 카메라는 jpeg 로 낸다
      image_cm_ = cm;
      char name[96];
      std::snprintf(name, sizeof name, "/%d_%06.1fs_tip%02dcm.jpg", image_seed_, stamp_.load(), cm);
      std::ofstream(images_ + name, std::ios::binary).write(reinterpret_cast<const char*>(m.data.data()), static_cast<std::streamsize>(m.data.size()));
    }, srf_engine::QOS_SENSOR_DATA);
    subscribe<String>("rl_pick/descend", [this](const String& m) { ++descents_; note("descend", Json::parse(m.data).value_or(Json::object())); });  // 내리기 시작: 미션이 본 자리
    subscribe<String>("object_detector/shapes", [this](const String& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (watch_.is_open()) record("shapes", Json::parse(m.data).value_or(Json::object()));
    });
    subscribe<srf_engine::msgs::OccupancyGrid>("local_costmap/costmap", [this](const srf_engine::msgs::OccupancyGrid& m) {  // 막힌 칸 (몸 좌표): 주행이 왜 거절됐나
      std::lock_guard<std::mutex> lock(mutex_);
      if (!watch_.is_open() || stamp_ - costmap_time_ < 0.5) return;
      srf_engine::msgs::Transform body;  // costmap 이 쓰는 그 TF 로 (odom 토픽은 바퀴만 센 것이라 갈수록 어긋난다)
      try {
        body = buffer_.lookup_transform("base_footprint", m.header.frame_id).transform;
      } catch (const srf_tf::TransformException&) {
        return;
      }
      costmap_time_ = stamp_;
      std::string cells;
      for (std::size_t i = 0; i < m.data.size(); ++i) {
        if (m.data[i] < 100) continue;
        const auto p = srf_engine::math::apply(body, srf_engine::msgs::Point{m.info.origin.position.x + (static_cast<double>(i % m.info.width) + 0.5) * m.info.resolution,
                                                                             m.info.origin.position.y + (static_cast<double>(i / m.info.width) + 0.5) * m.info.resolution, 0.0});
        char cell[48];
        std::snprintf(cell, sizeof cell, "%s[%.3f,%.3f]", cells.empty() ? "" : ",", p.x, p.y);
        cells += cell;
      }
      Json json = Json::object();
      json["cells"] = Json::parse("[" + cells + "]").value_or(Json::array());
      try {  // 로봇이 아는 자기 자리 (진실값은 robot)
        const auto at = buffer_.lookup_transform("map", "base_footprint").transform;
        json["map_pose"] = pose_json(at.translation.x, at.translation.y, srf_engine::math::yaw_of(at.rotation));
      } catch (const srf_tf::TransformException&) {
      }
      record("costmap", json);
    }, srf_engine::QOS_LATCHED);
    subscribe<srf_engine::msgs::Path>("plan", [this](const srf_engine::msgs::Path& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      Json json = Json::array();
      for (const auto& p : m.poses) json.push(pose_json(p.pose.position.x, p.pose.position.y, srf_engine::math::yaw_of(p.pose.orientation)));
      record("plan", json);
    }, srf_engine::QOS_LATCHED);
    subscribe<srf_engine::msgs::MapMarkers>("map_markers", [this](const srf_engine::msgs::MapMarkers& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      markers_ = m;
    }, srf_engine::QOS_LATCHED);
    for (const std::string topic : {"cmd_vel_nav", "cmd_vel"})  // controller 가 낸 명령 · 바퀴로 간 명령 (매끄러움을 견줄 때)
      subscribe<srf_engine::msgs::Twist>(topic, [this, topic](const srf_engine::msgs::Twist& m) {
        std::lock_guard<std::mutex> lock(mutex_);
        Json json = Json::array();
        json.push(rounded(m.linear.x)), json.push(rounded(m.angular.z));
        record(topic, json);
      }, srf_engine::QOS_CMD_VEL);
    subscribe<srf_engine::msgs::DiagnosticArray>("diagnostics", [this](const srf_engine::msgs::DiagnosticArray& m) {
      for (const auto& s : m.status)
        if (s.hardware_id == "rl_pick" || s.hardware_id == "rl_nav_controller") {
          std::lock_guard<std::mutex> lock(mutex_);
          for (const auto& kv : s.values) pick_[(s.hardware_id == "rl_pick" ? "" : "nav ") + kv.key] = kv.value;
          if (s.hardware_id == "rl_nav_controller") {  // 정책이 몬 몫과 RPP 가 대신 몬 까닭 (1 Hz)
            Json json = Json::object();
            json["message"] = s.message;
            for (const auto& kv : s.values) json[kv.key] = kv.value;
            record("nav", json);
          }
        }
    });
    subscribe<srf_engine::msgs::JointState>("joint_states", [this](const srf_engine::msgs::JointState&) {
      try {
        const auto tip = buffer_.lookup_transform("base_footprint", "end_effector_link").transform.translation;
        const auto camera = buffer_.lookup_transform("base_footprint", "camera_depth_optical_frame").transform;
        const auto look = srf_engine::math::rotate(camera.rotation, {0.0, 0.0, 1.0});
        std::lock_guard<std::mutex> lock(mutex_);
        tip_z_ = tip.z;
        if (!watch_.is_open()) return;
        Json json = Json::object();
        json["x"] = rounded(tip.x), json["y"] = rounded(tip.y), json["z"] = rounded(tip.z);
        Json at = Json::array();  // 깊이 카메라 자리 · 보는 쪽 (몸 기준) — 물건까지의 깊이를 셀 때
        for (const double v : {camera.translation.x, camera.translation.y, camera.translation.z, look.x, look.y, look.z}) at.push(rounded(v));
        json["camera"] = at;
        record("tip", json);
      } catch (const std::exception&) {
      }
    });
  }

  [[nodiscard]] double stamp() const { return stamp_; }
  [[nodiscard]] int descents() const { return descents_; }  // 지금까지 내려간 번 (원본 앱은 이 토픽을 안 낸다: 0)
  double nav_seconds(const char* key) {  // 주행 진단의 누적 초
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = pick_.find(std::string("nav ") + key);
    return it == pick_.end() ? 0.0 : std::stod(it->second);
  }
  [[nodiscard]] double tip_z() { return std::lock_guard<std::mutex>(mutex_), tip_z_; }
  // 그 자리 (지도 = 진실 좌표) 20 cm 안에 형태 마커가 있나
  [[nodiscard]] bool sees(double x, double y) {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::any_of(markers_.markers.begin(), markers_.markers.end(),
                       [&](const auto& m) { return m.owner == "object_detector" && std::hypot(m.pose.position.x - x, m.pose.position.y - y) < 0.2; });
  }
  Json latest_truth() { return std::lock_guard<std::mutex>(mutex_), truth_; }
  // 그 자리의 마커가 seen 인 채로 1 s 이어질 때까지 (20 s 까지)
  void wait_marker(double x, double y, bool seen) {
    for (int i = 0, same = 0; i < 400 && same < 20; ++i, wait(0.05)) same = sees(x, y) == seen ? same + 1 : 0;
  }
  // 지도 위 자기 자리가 시작 자리에서 5 cm · 5° 안인가
  [[nodiscard]] bool localized(const srf_engine::msgs::Pose2D& start) {
    try {
      const auto t = buffer_.lookup_transform("map", "base_footprint").transform;
      return std::hypot(t.translation.x - start.x, t.translation.y - start.y) < 0.05 && std::abs(std::remainder(srf_engine::math::yaw_of(t.rotation) - start.theta, 2 * std::acos(-1.0))) < 0.09;
    } catch (const std::exception&) {
      return false;
    }
  }
  // 지금 있는 물건 (25 cm) · 상자 (35 cm) 어느 것 곁도 아닌 형태 마커 = 앞선 판의 것
  [[nodiscard]] bool stale() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto near = [&](const auto& m, const char* kind, double r) {
      const auto& all = truth_[kind].as_array();
      return std::any_of(all.begin(), all.end(), [&](const Json& i) { return std::hypot(m.pose.position.x - i["x"].as_double(), m.pose.position.y - i["y"].as_double()) < r; });
    };
    return std::any_of(markers_.markers.begin(), markers_.markers.end(), [&](const auto& m) { return m.owner == "object_detector" && !near(m, "items", 0.25) && !near(m, "obstacles", 0.35); });
  }
  // 출발 자리로 순간이동한 뒤: 위치 추정이 자리 잡고 → lock on 을 풀고 재구성을 비우고 → 앞선 판의 마커가 다 사라질 때까지 (각각 30 s 까지). 못 하면 false
  bool settle(const srf_engine::msgs::Pose2D& start) {
    const auto steady = [](const std::function<bool()>& ok) {
      int same = 0;
      for (int i = 0; i < 600 && same < 40; ++i, wait(0.05)) same = ok() ? same + 1 : 0;
      return same >= 40;  // 2 s 이어서
    };
    if (!steady([&] { return localized(start); })) return false;
    service("object_detector/shape_lock", Json::parse(R"({"name":""})").value());
    (void)call_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>("point_cloud_reconstruction/reset", {});
    return steady([this] { return !stale(); });
  }
  // 이 말 뒤에 새로 왔고 done 인 진실값 (seconds 까지 기다리고, 안 되면 마지막 것)
  Json truth(const std::function<bool(const Json&)>& done, double seconds) {
    int before = -1;
    for (double waited = 0.0;; waited += 0.05, wait(0.05)) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (before < 0) before = truths_;
      if (waited >= seconds || (truths_ > before + 1 && done(truth_))) return truth_;
    }
  }
  std::map<std::string, std::string> pick() { return std::lock_guard<std::mutex>(mutex_), pick_; }
  void service(const std::string& name, const Json& request) { (void)call_service<String, String>(name, String{request.dump()}); }
  void set(const std::string& node, const std::string& name, const srf_engine::ParamValue& value) {
    using namespace srf_engine::msgs::rcl_interfaces;
    SetParametersRequest request;
    request.parameters.push_back({name, srf_engine::parameter_value_message(value)});
    const auto response = call_service<SetParametersRequest, SetParametersResponse>(node + "/set_parameters", request);
    if (response.results.empty() || !response.results[0].successful) throw std::runtime_error(node + " " + name + " 를 못 바꿨다");
  }
  // 스킬 하나를 끝까지. {state, detail}
  Json skill(Json request, double limit) {
    const auto handle = skills_.send_goal(String{request.dump()});
    if (!handle->accepted()) return Json::parse(R"({"state":"rejected"})").value();
    auto result = handle->result(limit);
    if (result.status == srf_engine::GoalStatus::Accepted) {
      handle->cancel();
      result = handle->result(20.0);
    }
    const auto* text = std::any_cast<String>(&result.result);
    return text ? Json::parse(text->data).value_or(Json::object()) : Json::object();
  }
  void watch(const std::string& path, int seed) {
    std::lock_guard<std::mutex> lock(mutex_);
    watch_.open(path, std::ios::app);
    tip_time_ = robot_time_ = -1.0;
    Json json = Json::object();
    json["seed"] = image_seed_ = seed;
    image_cm_ = -1;
    record("begin", json);
  }
  void watch_cloud() {  // --watch-cloud: 기록의 97 % 를 차지해서 (미션 한 판 200 MB) 켤 때만 받는다
    subscribe<srf_engine::msgs::PointCloud2>("camera/depth/color/points", [this](const srf_engine::msgs::PointCloud2& m) {  // 몸 둘레 (앞뒤 · 좌우 0.5 m) 의 장애물 높이 점: 센서 좌표 → 몸 좌표
      std::lock_guard<std::mutex> lock(mutex_);
      std::vector<std::array<float, 3>> points;
      std::vector<std::array<std::uint8_t, 3>> colors;
      if (!watch_.is_open() || stamp_ - cloud_time_ < 0.5 || !srf_engine::read_cloud(m, points, colors)) return;
      srf_engine::msgs::Transform body;
      try {
        body = buffer_.lookup_transform("base_footprint", m.header.frame_id, m.header.stamp).transform;
      } catch (const srf_tf::TransformException&) {
        return;
      }
      cloud_time_ = stamp_;
      std::string rows;
      for (const auto& p : points) {
        const auto q = srf_engine::math::apply(body, srf_engine::msgs::Point{p[0], p[1], p[2]});
        if (q.z < 0.05 || q.z > 0.5 || std::abs(q.x) > 0.5 || std::abs(q.y) > 0.5 || p[0] * p[0] + p[1] * p[1] + p[2] * p[2] < 0.09) continue;
        char row[96];
        std::snprintf(row, sizeof row, "%s[%.4f,%.4f,%.4f,%.3f,%.3f,%.3f]", rows.empty() ? "" : ",", p[0], p[1], p[2], q.x, q.y, q.z);
        rows += row;
      }
      Json json = Json::object();
      json["points"] = Json::parse("[" + rows + "]").value_or(Json::array());
      record("cloud", json);
    }, srf_engine::QOS_SENSOR_DATA);
  }
  void save_images(const std::string& folder) {
    std::lock_guard<std::mutex> lock(mutex_);
    images_ = folder;
  }
  void unwatch() {
    std::lock_guard<std::mutex> lock(mutex_);
    watch_.close();
  }
  void note(const std::string& kind, const Json& json) {
    std::lock_guard<std::mutex> lock(mutex_);
    record(kind, json);
  }

 private:
  void record(const std::string& kind, const Json& json) {
    if (!watch_.is_open()) return;
    if (kind == "tip" || kind == "robot") {  // 100 Hz 를 20 Hz 로 — 미션 한 판이 수십 MB 가 된다
      double& last = kind == "tip" ? tip_time_ : robot_time_;
      if (stamp_ - last < 0.045) return;
      last = stamp_;
    }
    char stamp[32];
    std::snprintf(stamp, sizeof stamp, "%.3f", stamp_.load());
    watch_ << "{\"t\":" << stamp << ",\"" << kind << "\":" << json.dump() << "}\n";
  }

  double tip_time_ = -1.0, robot_time_ = -1.0;
  double costmap_time_ = -1.0, cloud_time_ = -1.0;
  std::string images_;
  int image_seed_ = 0, image_cm_ = -1;
  srf_tf::Buffer buffer_;
  srf_tf::TransformListener listener_;
  Client skills_;
  std::mutex mutex_;
  Json truth_;
  int truths_ = 0;
  srf_engine::msgs::MapMarkers markers_;
  double tip_z_ = 1.0;
  std::map<std::string, std::string> pick_;
  std::atomic<double> stamp_{0.0};
  std::atomic<int> descents_{0};
  std::ofstream watch_;
};

Json object(std::initializer_list<std::pair<const char*, Json>> items) {
  Json json = Json::object();
  for (const auto& [key, value] : items) json[key] = value;
  return json;
}

struct Box {  // --boxes 한 칸: 시작 뒤 from 초에 (x, y, yaw) 에 놓고 until 초에 치운다
  double from = 0.0, x = 0.0, y = 0.0, yaw = 0.0, until = 1e9;
  bool placed = false, removed = false;
};
std::vector<Box> parse_boxes(const std::string& text) {
  std::vector<Box> out;
  std::istringstream all(text);
  for (std::string one; std::getline(all, one, ';');) {
    Box b;
    const int n = std::sscanf(one.c_str(), "%lf,%lf,%lf,%lf,%lf", &b.from, &b.x, &b.y, &b.yaw, &b.until);
    if (n < 4) throw std::invalid_argument("--boxes 는 언제,x,y,yaw[,언제까지];… — 받은 값: " + one);
    out.push_back(b);
  }
  return out;
}
// 처음에 있던 상자들이 밀린 거리의 합 (cm). 1 cm 아래는 흔들림으로 본다
double boxes_moved_cm(const Json& before, const Json& after) {
  double sum = 0.0;
  const auto &a = before["obstacles"].as_array(), &b = after["obstacles"].as_array();
  for (std::size_t i = 0; i < std::min(a.size(), b.size()); ++i)
    if (const double d = 100.0 * std::hypot(a[i]["x"].as_double() - b[i]["x"].as_double(), a[i]["y"].as_double() - b[i]["y"].as_double()); d > 1.0) sum += d;
  return sum;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help()) return std::printf("usage: rl_recycling_trial [--server HOST:PORT] …   붙을 App, 안 주면 127.0.0.1:9700. 나머지 옵션은 이 소스의 맨 위 주석\n"), 0;
  const int from = args.get("--from", 2000), count = args.get("--count", 30);
  const std::string out = args.get("--out", "result.csv"), pick_mode = args.get("--pick", ""), watch = args.get("--watch", "");
  const bool mission = args.flag("--mission");  // 물건 하나 집기 대신 분리수거 미션을 처음부터 끝까지 (물건 3 · 상자는 seed 대로)
  const int items = args.get("--items", 3), obstacles = args.get("--obstacles", -1);
  const auto skill = Json::parse(args.get("--skill", R"([{"skill":"recycle"}])"));
  if (!skill || !skill->is_array()) return std::fprintf(stderr, "--skill 은 스킬 목록 (JSON 배열) 이다\n"), 2;
  const auto boxes = parse_boxes(args.get("--boxes", ""));
  srf_engine::msgs::Pose2D start{0.55, 0.55, 0.0};  // --start "x,y,yaw": 걸린 자리에서 바로 시작하는 짧은 장면
  if (const std::string at = args.get("--start", ""); !at.empty() && std::sscanf(at.c_str(), "%lf,%lf,%lf", &start.x, &start.y, &start.theta) != 3)
    throw std::invalid_argument("--start 는 x,y,yaw — 받은 값: " + at);
  const double descend_speed = args.get("--descend-speed", 0.0), nudge = args.get("--nudge", 0.0), nudge_before = args.get("--nudge-before", 0.0);
  rl_recycling::register_recycle_action_codec();
  srf_engine::net::PeerNetworkOptions network;
  network.name = "pick_trial";
  network.servers = {args.get("--server", "127.0.0.1:9700")};
  if (const std::string detector = args.get("--detector", ""); !detector.empty()) network.servers.emplace_back(detector);
  network.security = false;  // 붙는 앱 (개발 중) 이 끈 것과 같게
  Trial* node = nullptr;
  srf_engine::App app([&node](srf_engine::Context& context) {
    std::vector<std::unique_ptr<srf_engine::Node>> nodes;
    auto trial = std::make_unique<Trial>(context);
    node = trial.get();
    nodes.push_back(std::move(trial));
    return nodes;
  }, network);
  Trial& trial = *node;
  for (int i = 0; i < 300 && trial.stamp() <= 0.0; ++i) wait(0.1);
  if (trial.stamp() <= 0.0) return std::fprintf(stderr, "진실값이 안 온다\n"), 1;
  trial.save_images(args.get("--images", ""));
  if (args.flag("--watch-cloud")) trial.watch_cloud();
  std::istringstream sets(args.get("--set", ""));
  for (std::string one; std::getline(sets, one, ';');) {
    const auto slash = one.find('/'), equal = one.find('=');
    if (slash == std::string::npos || equal == std::string::npos || equal < slash) return std::fprintf(stderr, "--set 은 노드/이름=값: %s\n", one.c_str()), 2;
    const std::string value = one.substr(equal + 1);
    trial.set(one.substr(0, slash), one.substr(slash + 1, equal - slash - 1), value == "true" || value == "false" ? srf_engine::ParamValue(value == "true") : srf_engine::ParamValue(std::stod(value)));
  }
  if (!pick_mode.empty()) trial.set("rl_pick", "enable", pick_mode == "on");
  if (const std::string nav = args.get("--nav", ""); !nav.empty()) trial.set("rl_controller_server", "FollowPath.enable", nav == "on");
  if (descend_speed > 0.0) trial.set("rl_pick", "descend_speed", descend_speed), trial.set("rl_pick", "max_time", 0.2 / descend_speed + 5.0);

  std::ofstream csv(out);
  csv << (mission ? "seed,state,correct,wrong,dropped,box_collisions,wall_collisions,total_s,box_moved_cm,settled,reset,policy_s,handover_s,realtime,detail\n"
                  : "seed,category,variant,lying,approach,approach_fine,pick,held,pick_s,total_s,descents,detail\n");
  int held_count = 0, first_count = 0, measured = 0;
  for (int seed = from; seed < from + count; ++seed) {
    if (mission) {
      (void)trial.skill(object({{"skill", "pose"}, {"name", "cruise"}}), 40.0);
      trial.service("recycling/reset", object({{"seed", seed}, {"items", items}, {"obstacles", obstacles}, {"robot_home", true}, {"robot", pose_json(start.x, start.y, start.theta)}}));
      const auto home = [&](const Json& t) { return t["seed"].as_int() == seed && std::hypot(t["robot"]["x"].as_double() - start.x, t["robot"]["y"].as_double() - start.y) < 0.05; };
      const bool reset = home(trial.truth(home, 10.0)), settled = trial.settle(start);
      if (!reset) std::printf("%d 장면이 안 되돌려졌다\n", seed);
      if (!settled) std::printf("%d 앞선 판이 안 비워졌다\n", seed);
      if (!watch.empty()) trial.watch(watch, seed);
      const Json before = trial.latest_truth();
      const double began = trial.stamp(), policy_s = trial.nav_seconds("policy_s"), handover_s = trial.nav_seconds("handover_s");
      const auto wall = std::chrono::steady_clock::now();
      std::atomic<bool> done{false};
      std::thread placer([&, todo = boxes]() mutable {
        while (!done) {
          const double t = trial.stamp() - began;
          for (auto& b : todo) {
            if (!b.placed && t >= b.from) {
              b.placed = true;
              trial.service("sim/edit", object({{"kind", "obstacle"}, {"action", "add"}, {"x", b.x}, {"y", b.y}, {"yaw", b.yaw}}));
              trial.note("box", object({{"x", b.x}, {"y", b.y}}));
            }
            if (b.placed && !b.removed && t >= b.until) {
              b.removed = true;
              const Json truth = trial.latest_truth();
              const auto& all = truth["obstacles"].as_array();
              std::size_t near = 0;
              const auto far = [&](std::size_t i) { return std::hypot(all[i]["x"].as_double() - b.x, all[i]["y"].as_double() - b.y); };
              for (std::size_t i = 1; i < all.size(); ++i)
                if (far(i) < far(near)) near = i;
              if (!all.empty()) {
                trial.service("sim/edit", object({{"kind", "obstacle"}, {"action", "remove"}, {"index", static_cast<int>(near)}}));
                const std::size_t left = all.size();  // 번호가 당겨진 진실값이 온 뒤에 다음 것을 치운다
                (void)trial.truth([&](const Json& now) { return now["obstacles"].as_array().size() < left; }, 2.0);
              }
            }
          }
          wait(0.05);
        }
      });
      Json result = Json::object();
      for (const Json& one : skill->as_array()) result = trial.skill(one, 1500.0);  // 차례로. 결과는 마지막 것
      done = true;
      placer.join();
      const double total = trial.stamp() - began, realtime = total / std::chrono::duration<double>(std::chrono::steady_clock::now() - wall).count();
      const Json after = trial.truth([](const Json&) { return true; }, 5.0);
      const Json& summary = after["summary"];
      trial.unwatch();
      std::string detail = result["detail"].as_string() + result["error"].as_string();
      for (auto& c : detail)
        if (c == ',' || c == '\n') c = ' ';
      std::ostringstream row;
      row << seed << ',' << result["state"].as_string("none") << ',' << summary["correct"].as_int() << ',' << summary["wrong"].as_int() << ',' << summary["dropped"].as_int() << ','
          << summary["box_collisions"].as_int() << ',' << summary["wall_collisions"].as_int() << ',' << rounded(total) << ',' << rounded(boxes_moved_cm(before, after)) << ',' << settled << ',' << reset << ','
          << rounded(trial.nav_seconds("policy_s") - policy_s) << ',' << rounded(trial.nav_seconds("handover_s") - handover_s) << ',' << rounded(realtime) << ',' << detail;
      csv << row.str() << std::endl;
      std::printf("%s\n", row.str().c_str());
      std::fflush(stdout);
      if (!settled || !reset) continue;  // 줄은 남기고 합에서는 뺀다
      ++measured;
      held_count += static_cast<int>(summary["correct"].as_int());
      continue;
    }
    static const char* const kCategories[] = {"can", "pet", "paper"};
    static const double kHeadings[] = {0, 15, 30, 345};  // 출발 자리에서 0.6 m 까지 비고 카메라에 드는 쪽 (도)
    std::mt19937 rng(static_cast<std::uint32_t>(seed));
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const std::string category = kCategories[seed % 3];
    const bool lying = seed / 3 % 2 == 1;
    double heading = 0.0, x = 0.0, y = 0.0;
    const auto step = [&](const Json& request, double limit) { return trial.skill(request, limit)["state"].as_string("none"); };

    // 장면: 빈 미로 · 로봇은 출발 자리 (0.55, 0.55) · 물건 하나. 부탁마다 진실값이 그렇게 될 때까지 기다린다 (진실값은 0.5 s 마다라 지난 것이 섞인다)
    (void)trial.skill(object({{"skill", "pose"}, {"name", "cruise"}}), 40.0);
    trial.service("recycling/reset", object({{"seed", seed}, {"items", 0}, {"obstacles", 0}, {"robot_home", true}}));
    Json truth = trial.truth([&](const Json& t) { return t["seed"].as_int() == seed && std::hypot(t["robot"]["x"].as_double() - 0.55, t["robot"]["y"].as_double() - 0.55) < 0.05; }, 10.0);
    for (const auto& item : truth["items"].as_array()) trial.service("sim/edit", object({{"action", "remove"}, {"id", item["id"]}}));
    for (std::size_t i = truth["obstacles"].as_array().size(); i-- > 0;) trial.service("sim/edit", object({{"action", "remove"}, {"kind", "obstacle"}, {"index", 0}}));
    truth = trial.truth([](const Json& t) { return t["items"].as_array().empty() && t["obstacles"].as_array().empty(); }, 10.0);
    if (!truth["items"].as_array().empty()) {
      csv << seed << ',' << category << ",,,unmeasured,,,,,,,장면을 못 비웠다" << std::endl;
      continue;
    }
    if (!trial.settle(start)) {
      csv << seed << ',' << category << ",,,unmeasured,,,,,,,앞선 판이 안 비워졌다" << std::endl;
      std::printf("%d %-5s | 못 잼: 앞선 판이 안 비워졌다\n", seed, category.c_str());
      continue;
    }
    for (int tries = 0; tries < 8 && truth["items"].as_array().empty(); ++tries) {  // 벽 가까이는 월드가 안 받는다 → 다시 뽑는다 (seed 가 같으면 같은 자리)
      heading = kHeadings[rng() % std::size(kHeadings)] * M_PI / 180.0;
      const double distance = 0.40 + 0.15 * unit(rng);
      x = truth["robot"]["x"].as_double() + distance * std::cos(heading), y = truth["robot"]["y"].as_double() + distance * std::sin(heading);
      trial.service("sim/edit", object({{"action", "add"}, {"category", category}, {"x", x}, {"y", y}}));
      truth = trial.truth([](const Json& t) { return !t["items"].as_array().empty(); }, 3.0);
    }
    const double yaw = 2.0 * M_PI * unit(rng);
    if (truth["items"].as_array().empty()) {
      csv << seed << ',' << category << ",,,unmeasured,,,,,,,물건을 못 놓았다" << std::endl;
      continue;
    }
    const auto id = truth["items"].as_array()[0]["id"];
    trial.service("sim/edit", object({{"action", "rotate"}, {"id", id}, {"yaw", yaw}}));
    trial.service("sim/edit", object({{"action", "tip"}, {"id", id}, {"lying", lying}}));
    const Json placed = trial.truth([&](const Json& t) { return t["items"].as_array().at(0)["lying"].as_bool() == lying; }, 3.0)["items"].as_array().at(0);
    trial.wait_marker(x, y, true);  // 새 물건의 마커가 지도에 오를 때까지
    if (!trial.sees(x, y)) {  // 여기서 접근을 시키면 미션이 앞선 판의 자리를 쫓는다
      csv << seed << ',' << category << ',' << placed["variant"].as_string() << ',' << lying << ",unmeasured,,,,,,,새 마커가 안 떴다" << std::endl;
      std::printf("%d %-5s %s | 못 잼: 새 마커가 안 떴다\n", seed, category.c_str(), lying ? "누움" : "섬");
      std::fflush(stdout);
      continue;
    }

    ++measured;
    const int descents = trial.descents();
    const double began = trial.stamp();
    std::string approach = step(object({{"skill", "approach"}}), 120.0), fine = "-", picked = "-", detail;
    double pick_s = 0.0;
    // 다가가기가 "앞 경로가 벽에 닿는다" 로 실패해도 대상은 정해졌다 (lock on) — 3D 접근이 짧게 옮겨 붙는다
    fine = step(object({{"skill", "approach_fine"}}), 120.0);
    if (fine == "done") {
      if (!watch.empty()) trial.watch(watch, seed);
      std::atomic<bool> done{false};
      const auto push = [&] {
        const Json item = trial.latest_truth()["items"].as_array().at(0);
        const Json to = object({{"action", "move"}, {"id", id}, {"x", item["x"].as_double() + nudge * std::sin(heading)}, {"y", item["y"].as_double() - nudge * std::cos(heading)}});
        trial.service("sim/edit", to);
        trial.note("nudge", to);
      };
      if (nudge != 0.0 && nudge_before > 0.0) wait(1.5), push(), wait(nudge_before);  // 견줄 것: 손이 멀 때 옮기면 따라오나
      std::thread nudger([&] {  // 손끝이 바닥 위 7 cm 아래로 내려오면 한 번 민다
        bool above = false;
        while (nudge != 0.0 && nudge_before == 0.0 && !done) {
          const double z = trial.tip_z();
          above = above || z > 0.09;
          if (above && z < 0.07) {
            return push();
          }
          wait(0.01);
        }
      });
      const double t = trial.stamp();
      const Json result = trial.skill(object({{"skill", "pick_depth"}, {"vla", false}}), 120.0);
      pick_s = trial.stamp() - t;
      done = true;
      nudger.join();
      picked = result["state"].as_string("none"), detail = result["detail"].as_string();
      trial.unwatch();
    }
    const double total = trial.stamp() - began;
    const auto is_held = [&](const Json& t) {
      return std::any_of(t["items"].as_array().begin(), t["items"].as_array().end(), [&](const Json& i) { return i["id"].as_int() == id.as_int() && i["state"].as_string() == "held"; });
    };
    const bool held = picked == "done" && is_held(trial.truth(is_held, 2.0));
    const int tries = trial.descents() - descents;
    held_count += held, first_count += held && tries <= 1;
    for (auto& c : detail)
      if (c == ',' || c == '\n') c = ' ';
    csv << seed << ',' << category << ',' << placed["variant"].as_string() << ',' << (placed["lying"].as_bool() ? 1 : 0) << ',' << approach << ',' << fine << ',' << picked << ','
        << (held ? 1 : 0) << ',' << rounded(pick_s) << ',' << rounded(total) << ',' << tries << ',' << detail << std::endl;
    std::printf("%d %-5s %s | %s %s %s | held %d | 집기 %.1f s · 모두 %.1f s | %s\n", seed, category.c_str(), placed["lying"].as_bool() ? "누움" : "섬", approach.c_str(), fine.c_str(),
                picked.c_str(), held, pick_s, total, detail.c_str());
    std::fflush(stdout);
  }
  wait(1.5);
  if (mission) std::printf("맞게 넣은 것 %d (잰 판 %d · 못 잰 판 %d)", held_count, measured, count - measured);
  else std::printf("첫 시도에 쥔 것 %d · 다시 시도까지 %d / 잰 판 %d (못 잰 판 %d)", first_count, held_count, measured, count - measured);
  for (const auto& [key, value] : trial.pick()) std::printf(" · %s %s", key.c_str(), value.c_str());
  std::printf("\n");
  return 0;
}
