#include "object_detector_node.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <random>
#include <thread>
#include <tuple>
#include <utility>

#include "srf_map/nodes/map_marker_node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/http.hpp"
#include "srf_engine/util/json.hpp"
#include "nodes/model_config.hpp"
#include "nodes/server_health.hpp"
#include "robot_body.hpp"
#include <set>

namespace rl_recycling {

namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;
constexpr double kItemRadius = 0.033;  // 물품: 깊이 보이는 면 → 중심
constexpr double kStandingTopM = 0.08;       // 윗면이 이보다 높으면 서 있다 (mission pick.standing_top_m 과 같은 값)
constexpr double kLyingElongation = 1.6;     // depth 발자국 긴/짧은 축 비가 이만큼이면 긴 축을 믿는다 (pick.lying_elongation)
constexpr double kAngleConfidenceMin = 0.5;  // 검출 화면 각도를 믿는 신뢰도 (pick.angle_confidence_min)
constexpr double kItemMaxSize = 0.25;  // 물품 실제 크기 위 끝 (m) — 넘으면 박스를 잘못 본 것

srf_engine::Json numbers(std::initializer_list<double> values, int digits) {
  const double scale = std::pow(10.0, digits);
  srf_engine::Json out = srf_engine::Json::array();
  for (const double v : values) out.push(std::round(v * scale) / scale);
  return out;
}

srf_engine::Json box_json(const std::array<double, 4>& b) { return numbers({b[0], b[1], b[2], b[3]}, 0); }

}  // namespace

srf_engine::Json ObjectDetectorNode::select_model(const std::string& name) {
  srf_engine::Json out = srf_engine::Json::object();
  const bool valid = !name.empty() && std::all_of(name.begin(), name.end(), [](unsigned char c) { return std::isalnum(c) || c == '_' || c == '-' || c == '.'; });
  out["ok"] = valid;
  if (!valid) {
    out["error"] = "모델 이름이 틀렸다: " + name;
    return out;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    options_.detect_url = server_base(options_.detect_url) + "/detect/" + name;
  }
  std::string error;
  if (!set_configured_model(configs_dir(this->context()), "detector", name, error)) logger().warn("ObjectDetector: model.json: %s", error.c_str());  // 이번 실행에는 바뀌었다
  logger().info("ObjectDetector: 검출기 모델 → %s", name.c_str());
  out["name"] = name;
  publish_status(std::nullopt);
  return out;
}

ObjectDetectorNode::ObjectDetectorNode(srf_engine::Context& context, Options options)
    : Node(context, "object_detector"), options_(std::move(options)), gripper_mask_(options_.gripper_mask_path),
      footprint_(robot_footprint(this->context(), options_.urdf_path)) {
  tf_listener_ = std::make_unique<srf_tf::TransformListener>(tf_buffer_, *this);
  // 쓸 서버 · 모델: model.json 이 있으면 그것 (viz 에서 고른 것 — 다시 켜도 그대로. 서버에 기본 모델이 없다 — 주소 끝 /detect/<모델>)
  default_base_ = server_base(options_.detect_url);
  {
    const auto chosen = configured_value(configs_dir(this->context()), "detector", "url");
    const std::string base = chosen.empty() ? default_base_ : server_base(chosen);
    if (const auto model = configured_model(configs_dir(this->context()), "detector"); !model.empty()) options_.detect_url = base + "/detect/" + model;
    else if (!chosen.empty()) options_.detect_url = base + "/detect";
  }
  const auto load_ignore = [this](const std::string& path, const char* camera) {
    detector::DetectIgnore d;
    if (path.empty()) return d;
    std::ifstream in(path);
    std::stringstream text;
    text << in.rdbuf();
    if (const auto json = in ? srf_engine::Json::parse(text.str()) : std::nullopt) {
      d = detector::DetectIgnore::from_file(*json);
      logger().info("ObjectDetector: 거르기 %s %s — 클래스 %zu 개, default 넓이 %.0f, 마스크 덮임 %.2f", camera, path.c_str(), d.classes.size(), d.fallback.min_area, d.mask_cover);
    } else {
      logger().warn("ObjectDetector: 거르기 %s %s 를 못 읽었다 — 넓이로 거르지 않는다", camera, path.c_str());
    }
    return d;
  };
  ignore_realsense_ = load_ignore(options_.ignore_path_realsense, "realsense");
  const auto keep = [this](srf_engine::msgs::Image& slot, bool& seen) {
    return [this, &slot, &seen](const srf_engine::msgs::Image& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      slot = m;
      seen = true;
    };
  };
  lock_subscription_ = subscribe<srf_engine::msgs::String>("object_detector/lock", [this](const srf_engine::msgs::String& m) {
    set_lock(m.data.empty() ? std::nullopt : std::optional<std::string>(m.data));
  });
  map_subscription_ = subscribe<srf_engine::msgs::OccupancyGrid>("map", [this](const srf_engine::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    map_ = m;
  }, srf_engine::QOS_LATCHED);
  // 3D 재구성 (srf-point-cloud-reconstruction, 같은 PC) 의 바닥 위 물체 — 형태 마커의 재료
  objects_subscription_ = subscribe<srf_engine::msgs::MapMarkers>(options_.objects_topic, [this](const srf_engine::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    objects_ = m;
    ++objects_seq_;
  });
  markers_subscription_ = subscribe<srf_engine::msgs::MapMarkers>("map_markers", [this](const srf_engine::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    markers_ = m;
    if (!stale_checked_) {  // 처음 받은 목록: 앞서 돌던 object_detector 가 남긴 마커 (죽어서 못 지웠다) — 같은 물체가 두 번 찍혔다 (사용자 2026-12-15)
      stale_checked_ = true;
      for (const auto& marker : m.markers)
        if (marker.owner == "object_detector") stale_.push_back(marker.name);
    }
  }, srf_engine::QOS_LATCHED);
  color_subscription_ = subscribe<srf_engine::msgs::Image>(options_.color_topic, keep(color_, color_seen_));
  depth_subscription_ = subscribe<srf_engine::msgs::Image>(options_.depth_topic, [this](const srf_engine::msgs::Image& m) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      depths_.push_back(m);
      if (depths_.size() > 12) depths_.pop_front();  // ~0.4 s (30 장/s)
      depth_seen_ = true;
    }
  });
  create_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>("object_detector/watch", [this](const srf_engine::msgs::TriggerRequest&) {
    const bool on = !watching_.load();  // 토글
    set_watch(on);
    return srf_engine::msgs::TriggerResponse{true, on ? "검출 보기 켬" : "검출 보기 끔"};
  });
  create_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("object_detector/set_watch", [this](const srf_engine::msgs::SetBoolRequest& r) {
    set_watch(r.data);
    return srf_engine::msgs::SetBoolResponse{true, r.data ? "검출 보기 켬" : "검출 보기 끔"};
  });
  // 형태 마커에 종류 적기 (미션이 접근해서 검출기에 여러 번 물어 정한다): {"name": "shape_3", "class": "can"} — class "" 이면 지운다
  // 형태 마커 새로 재기 (미션이 팔로 밀거나 휘저어 물체가 움직였다): {"name": "shape_3"} — 모은 점을 비우고 지금 보이는 깊이로 다시 쌓는다 (이름은 그대로)
  //   안 비우면 예전 자리의 점과 섞여 가운데가 5.7 cm 어긋났고 그 자리를 쥐어 빈손이었다 (seed 42, 2026-12-13)
  // 형태 마커 lock on (미션이 다가가는 대상): {"name": "shape_3"} — 그 마커를 진한 색 · locked 로 낸다. name "" 이면 푼다
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>("object_detector/shape_lock", [this](const srf_engine::msgs::String& r) {
    const auto j = srf_engine::Json::parse(r.data).value_or(srf_engine::Json::object());
    std::lock_guard<std::mutex> lock(shape_class_mutex_);
    shape_lock_ = j["name"].as_string();
    return srf_engine::msgs::String{"{\"ok\":true}"};
  });
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>("object_detector/shape_reset", [this](const srf_engine::msgs::String& r) {
    const auto j = srf_engine::Json::parse(r.data).value_or(srf_engine::Json::object());
    std::lock_guard<std::mutex> lock(shape_class_mutex_);
    shape_reset_.insert(j["name"].as_string());
    return srf_engine::msgs::String{"{\"ok\":true}"};
  });
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>("object_detector/set_shape_class", [this](const srf_engine::msgs::String& r) {
    const auto j = srf_engine::Json::parse(r.data).value_or(srf_engine::Json::object());
    const std::string name = j["name"].as_string(), klass = j["class"].as_string();
    std::lock_guard<std::mutex> lock(shape_class_mutex_);
    if (klass.empty()) shape_class_.erase(name);
    else shape_class_[name] = klass;
    return srf_engine::msgs::String{"{\"ok\":true}"};
  });
  // 모델은 노드가 고른다 (서버에 기본 모델이 없다): 그 뒤 요청은 POST <서버>/detect/<모델>
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>("object_detector/model", [this](const srf_engine::msgs::String& r) {
    const auto req = srf_engine::Json::parse(r.data).value_or(srf_engine::Json::object());
    srf_engine::Json out = srf_engine::Json::object();
    if (req["url"].is_string() && !req.contains("name")) {  // 서버만 바꾼다 ({"url"}) — 모델은 그대로, model.json detector.url 에 남긴다 (사용자 2026-12-11)
      const std::string base = server_base(req["url"].as_string());
      {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto at = options_.detect_url.find("/detect/");
        options_.detect_url = base + (at == std::string::npos ? std::string("/detect") : options_.detect_url.substr(at));
      }
      std::string error;
      out["ok"] = set_configured_value(configs_dir(this->context()), "detector", "url", base, error);
      if (!error.empty()) out["error"] = error;
      out["url"] = srf_engine::http::shown_url(base);
      publish_status(std::nullopt);
      return srf_engine::msgs::String{out.dump()};
    }
    return srf_engine::msgs::String{select_model(req.contains("name") ? req["name"].as_string() : "").dump()};
  }, srf_engine::ServiceIntrospection::Metadata);  // 서버 주소에 열쇠가 들었을 수 있다
  // 기억 마커 (미션 "기억" 스킬): 트랙과 같은 목록 · 같은 발행 길 (map_marker), 자동으로 지우지 않는다
  const auto memory_reply = [this](bool ok, const std::string& error) {
    srf_engine::Json out = srf_engine::Json::object(), memory = srf_engine::Json::array();
    std::string tracks;
    {
      std::lock_guard<std::mutex> guard(marks_mutex_);
      const auto all = detector::tracks_json(marks_);
      for (const auto& t : all.as_array())
        if (t["state"].as_string() == "memory") memory.push(t);
      tracks = all.dump();
    }
    publish<srf_engine::msgs::String>("object_detector/tracks", srf_engine::msgs::String{tracks}, srf_engine::QOS_LATCHED);
    out["ok"] = ok;
    if (!error.empty()) out["error"] = error;
    out["memory"] = std::move(memory);
    return srf_engine::msgs::String{out.dump()};
  };
  // 이름: 1~40 바이트, 영문 · 숫자 · _ · - · 한글 (마커 이름 memory_<name> 이 된다)
  const auto valid_name = [](const std::string& name) {
    return !name.empty() && name.size() <= 40 && std::all_of(name.begin(), name.end(), [](unsigned char c) { return std::isalnum(c) || c == '_' || c == '-' || c >= 0x80; });
  };
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>("object_detector/remember", [this, memory_reply, valid_name](const srf_engine::msgs::String& r) {
    const auto req = srf_engine::Json::parse(r.data).value_or(srf_engine::Json::object());
    const std::string name = req["name"].as_string();
    if (!valid_name(name)) return memory_reply(false, "이름이 틀렸다 (1~40 바이트, 영문 · 숫자 · _ · - · 한글): " + name);
    if (!req["x"].is_number() || !req["y"].is_number()) return memory_reply(false, "x · y (map, m) 가 없다");
    srf_engine::msgs::MapMarkers out;
    out.header = srf_engine::msgs::Header{now(), "map"};
    {
      std::lock_guard<std::mutex> guard(marks_mutex_);
      const auto k = detector::remember_mark(marks_, next_mark_id_, name, req["category"].as_string("place"),
                                             {req["x"].as_double(), req["y"].as_double(), req["z"].as_double(0.0)}, req["yaw"].as_double(0.0));
      out.markers.push_back(detector::map_marker(marks_[k]));
    }
    try {
      (void)call_service<srf_engine::msgs::MapMarkers, srf_engine::msgs::Bool>("map_marker/upsert", out);
    } catch (const std::exception& e) {
      return memory_reply(false, std::string("map_marker 에 못 넣었다: ") + e.what());
    }
    return memory_reply(true, "");
  });
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>("object_detector/forget", [this, memory_reply](const srf_engine::msgs::String& r) {
    const auto req = srf_engine::Json::parse(r.data).value_or(srf_engine::Json::object());
    const std::string name = req["name"].as_string();
    bool gone = false;
    {
      std::lock_guard<std::mutex> guard(marks_mutex_);
      gone = detector::forget_mark(marks_, name);
    }
    if (!gone) return memory_reply(false, "기억 마커가 없다: " + name);
    try {
      (void)call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("map_marker/remove", srf_engine::msgs::String{"memory_" + name});
    } catch (const std::exception& e) {
      return memory_reply(false, std::string("map_marker 에서 못 지웠다: ") + e.what());
    }
    return memory_reply(true, "");
  });
  publish<srf_engine::msgs::String>("object_detector/tracks", srf_engine::msgs::String{"[]"}, srf_engine::QOS_LATCHED);
  publish_status("");
  shape_thread_ = std::thread([this] { shape_loop(); });  // 형태 마커: 늘 (3D 재구성이 물체를 내는 동안)
  for (int i = 0; i < kInFlight; ++i) watchers_.emplace_back([this] { watch_loop(); });  // YOLO: 미션이 켜거나 (set_watch) 화면에 형태 마커가 있을 때
  health_ = std::thread([this] {
    while (!closing_.load()) {
      std::vector<std::string> stale;  // 남은 마커 지우기 — 서비스 부르기는 구독 콜백 밖 (이 스레드) 에서
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stale.swap(stale_);
      }
      if (!stale.empty()) {
        std::string names;
        for (const auto& n : stale) names += (names.empty() ? "" : ",") + n;
        try {
          (void)call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("map_marker/remove", srf_engine::msgs::String{names});
          logger().info("ObjectDetector: 앞서 돌던 검출기가 남긴 마커 %zu 개를 지웠다 (%s)", stale.size(), names.c_str());
        } catch (const std::exception& e) {
          logger().warn("ObjectDetector: 남은 마커를 못 지웠다: %s", e.what());
        }
      }
      // 고를 수 있는 서버: 실행 옵션의 서버 · 이 PC (시뮬레이터와 서버를 한 PC 에서) · 지금 쓰는 서버
      const std::string current = server_base(detect_url());
      std::set<std::string> bases{default_base_, "http://127.0.0.1:8768", current};
      srf_engine::Json all = srf_engine::Json::object();
      std::string health = "null";
      for (const auto& base : bases) {
        auto h = server_health(base);
        if (base == current) health = h.dump();
        all[h["url"].as_string()] = std::move(h);
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        server_ = health;
        servers_ = all.dump();
      }
      publish_status(std::nullopt);
      for (int i = 0; i < 30 && !closing_.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  });
  {
    // 카메라 방향·화각 (viz 가 TF·URDF 로 구한 카메라 자리에서 지도엔 부채꼴, 3D 엔 사각뿔로 그린다). 세로 화각 = 영상 비율 (RealSense 16:9)
    const auto vfov = [](double hfov_deg, double aspect) { return 2.0 * std::atan(std::tan(hfov_deg * kDeg / 2.0) * aspect) / kDeg; };
    srf_engine::Json cameras = srf_engine::Json::array();
    const auto add = [&](const char* name, const std::string& frame, double hfov_deg, double aspect, double range_m) {
      srf_engine::Json c = srf_engine::Json::object();
      c["name"] = name;
      c["frame"] = frame;
      c["hfov_deg"] = hfov_deg;
      c["vfov_deg"] = vfov(hfov_deg, aspect);
      c["range_m"] = range_m;
      cameras.push(c);
    };
    add("RealSense", options_.camera_frame, options_.camera.color_hfov_deg, 9.0 / 16.0, 1.6);
    srf_engine::Json out = srf_engine::Json::object();
    out["cameras"] = cameras;
    publish<srf_engine::msgs::String>("camera/fov", srf_engine::msgs::String{out.dump()}, srf_engine::QOS_LATCHED);
  }
  logger().info("ObjectDetector: ready (service=object_detector/watch, topic=object_detector/seen, detect=%s)", srf_engine::http::shown_url(options_.detect_url).c_str());
}

ObjectDetectorNode::~ObjectDetectorNode() {
  closing_.store(true);
  if (health_.joinable()) health_.join();
  watching_.store(false);
  for (auto& t : watchers_) t.join();
  if (shape_thread_.joinable()) shape_thread_.join();
}

void ObjectDetectorNode::shape_loop() {
  // 형태 마커 = 3D 재구성 (srf-point-cloud-reconstruction) 이 낸 바닥 위 물체 (<objects_topic>). 여러 장 · 여러 방향을 모으고 치운 물체를 지우는 일은
  //   TSDF 가 한다 (사용자 2026-12-15) — 여기서는 장마다 바뀌는 물체 (object_<n>) 에 오래 가는 번호 (shape_<id>) 를 붙이고, 거르고, map_marker 에 올린다
  struct Shape {
    int id = 0;
    srf_engine::msgs::Vector3 at, scale;  // 지도 · (바닥 긴 변, 바닥 짧은 변, 높이)
    double yaw = 0.0, last_seen = 0.0;     // 바닥 긴 변 방향
    int seen = 0;                          // 재구성이 이 물체를 낸 번 수
    double fresh_until = -1.0;             // 새로 재는 중 (미션이 밀어 움직였다 — shape_reset): 이때까지 20 cm 안 새 물체가 이 이름을 이어받는다
  };
  // 재구성 마커 (local x = 장축 · z = 짧은 축, scale 같은 순서) → 바닥 상자 (가장 위를 향한 축 = 높이, 남은 둘 중 긴 쪽 = 바닥 긴 변)
  const auto floor_box = [](const srf_engine::msgs::MapMarker& m, Shape& s) {
    const std::array<double, 3> len{m.scale.x, m.scale.y, m.scale.z};
    std::array<srf_engine::msgs::Vector3, 3> dir;
    for (int i = 0; i < 3; ++i) dir[i] = srf_engine::math::rotate(m.pose.orientation, {i == 0 ? 1.0 : 0.0, i == 1 ? 1.0 : 0.0, i == 2 ? 1.0 : 0.0});
    int up = 0;
    for (int i = 1; i < 3; ++i)
      if (std::abs(dir[i].z) > std::abs(dir[up].z)) up = i;
    const int a = (up + 1) % 3, b = (up + 2) % 3, lng = len[a] >= len[b] ? a : b, shrt = lng == a ? b : a;
    s.at = {m.pose.position.x, m.pose.position.y, m.pose.position.z};
    s.scale = {len[lng], len[shrt], len[up]};
    s.yaw = std::atan2(dir[lng].y, dir[lng].x);
  };
  const auto inside_of = [](const Shape& box, double x, double y, double margin) {
    const double c = std::cos(box.yaw), sn = std::sin(box.yaw), dx = x - box.at.x, dy = y - box.at.y;
    return std::abs(c * dx + sn * dy) <= box.scale.x / 2 + margin && std::abs(-sn * dx + c * dy) <= box.scale.y / 2 + margin;
  };
  std::vector<Shape> shapes;
  // 지운 마커 (사용자 2026-12-16 "한번이라도 마커가 있으면 그걸 존중"): 같은 자리 (10 cm 안) 에 다시 나오면 번호 · 본 번 수 · YOLO 표 · 종류를 이어받는다 —
  //   재구성이 잠깐 빠뜨릴 때마다 새 번호가 되어 표가 처음부터 (콜라 shape_1 → 4 → 7 → 8, 1 표로 paper)
  struct Retired {
    Shape shape;
    double at = 0.0;  // 지운 시각
    std::map<std::string, int> votes;
    std::string klass;
  };
  std::vector<Retired> retired;
  constexpr double kRetiredKeep = 120.0;
  int next_id = 0;
  double claimed = 0.0;
  std::uint64_t objects_seen = 0;
  const auto name_of = [](const Shape& m) { return "shape_" + std::to_string(m.id); };
  const auto remove = [this](const std::string& name) {
    try {
      (void)call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("map_marker/remove", srf_engine::msgs::String{name});
    } catch (const std::exception& e) {
      logger().warn("ObjectDetector: map_marker 에서 못 지웠다: %s", e.what());
    }
  };
  while (!closing_.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    detector::Frame frame;
    std::optional<srf_engine::msgs::OccupancyGrid> map;
    std::vector<srf_engine::msgs::MapZone> bins;  // 회수통 구역 — 안의 물체는 회수통이라 뺀다
    srf_engine::msgs::MapMarkers objects;
    bool fresh = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!(color_seen_ && depth_seen_) || color_.header.stamp <= claimed) continue;
      claimed = color_.header.stamp;
      frame.color = color_;
      frame.depth = *std::min_element(depths_.begin(), depths_.end(), [&](const auto& a, const auto& b) {
        return std::abs(a.header.stamp - color_.header.stamp) < std::abs(b.header.stamp - color_.header.stamp);
      });
      map = map_;
      for (const auto& z : markers_.zones)
        if (z.kind == "bin") bins.push_back(z);
      fresh = objects_seq_ > objects_seen;
      objects_seen = objects_seq_;
      objects = objects_;
    }
    frame.model = options_.camera;
    const double stamp = frame.color.header.stamp;
    // 영상 시각 TF 가 올 때까지 0.6 s 까지 기다린다 — 실기는 TF (map→base) 가 영상보다 0.2 ~ 0.3 s 늦게 와서 (2026-12-16 녹화) 기다리지 않으면
    //   늘 "아직 없다" 로 건너뛰어 형태 마커가 하나도 안 생겼다
    const auto tf_wait_until = std::chrono::steady_clock::now() + std::chrono::milliseconds(600);
    bool has_tf = false;
    while (!has_tf && !closing_.load()) {
      try {
        frame.base_from_camera = tf_buffer_.lookup_transform("base_link", options_.camera_frame, stamp).transform;
        frame.base_from_depth = tf_buffer_.lookup_transform("base_link", options_.depth_frame, stamp).transform;
        frame.tcp = tf_buffer_.lookup_transform("base_link", "end_effector_link", stamp).transform.translation;
        frame.gripper_z = frame.tcp->z;
        frame.map_from_base = tf_buffer_.lookup_transform("map", "base_link", stamp).transform;
        has_tf = true;
      } catch (const std::exception&) {
        if (std::chrono::steady_clock::now() >= tf_wait_until) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
    if (!has_tf) continue;  // 그래도 없다 (지도 TF 가 아직 없다) — 다음 장에
    const auto& map_from_base = *frame.map_from_base;
    const auto base_from_map = srf_engine::math::inverse(map_from_base);
    {  // 새로 잴 마커 (shape_reset): 자리는 둔다 — 가까운 새 물체가 이어받을 기준
      std::lock_guard<std::mutex> lock(shape_class_mutex_);
      for (auto& m : shapes)
        if (shape_reset_.erase(name_of(m)) > 0) {
          m.fresh_until = stamp + 3.0, m.seen = 0;
          logger().info("ObjectDetector: [형태] %s 를 새로 잰다", name_of(m).c_str());
        }
    }
    if (frame.tcp) {  // 손끝 둘레 5 cm 의 깊이 점 수 — 미션이 쥐고 있나 계속 본다 (그리퍼 사이에 든 것은 손가락 마스크 밖에 점으로 보인다)
      const int n = detector::points_near(frame, {}, *frame.tcp, 0.05);
      publish<srf_engine::msgs::String>("object_detector/held", srf_engine::msgs::String{"{\"stamp\":" + std::to_string(stamp) + ",\"points\":" + std::to_string(n) + "}"});
    }
    const auto& cfg = ignore_realsense_.depth;
    // 이 회의 물체 (base_link — 미션이 lock on 한 것을 지금 자리로 쓴다). 거른 것은 까닭과 함께
    srf_engine::Json boxes = srf_engine::Json::array();
    const auto note = [&](const Shape& f, const std::string& why, int id) {
      srf_engine::Json one = srf_engine::Json::object();
      const auto b = srf_engine::math::apply(base_from_map, srf_engine::msgs::Point{f.at.x, f.at.y, f.at.z});
      one["size"] = numbers({f.scale.x, f.scale.y, f.scale.z}, 3);  // 바닥 긴 변 · 짧은 변 · 높이
      one["base"] = numbers({b.x, b.y, b.z}, 4);
      const double axis = std::remainder(f.yaw - srf_engine::math::yaw_of(map_from_base.rotation), 2.0 * M_PI);
      one["axis"] = std::round(axis * 1e4) / 1e4;
      one["elongation"] = std::round(f.scale.x / std::max(f.scale.y, 0.01) * 100) / 100;
      if (!why.empty()) {
        one["rejected"] = why;
        // 거른 까닭을 로그로 (같은 10 cm 칸은 5 s 에 한 번) — 실기에서 "왜 안 잡히나" 를 바로 본다
        static std::map<std::pair<int, int>, double> said;
        const auto cell = std::make_pair(static_cast<int>(std::floor(f.at.x * 10)), static_cast<int>(std::floor(f.at.y * 10)));
        const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (now - said[cell] > 5.0) {
          said[cell] = now;
          logger().info("ObjectDetector: [형태] 거름 (%.2f, %.2f) %.0f×%.0f×%.0f cm 바닥 위 %.0f cm — %s", f.at.x, f.at.y, f.scale.x * 100, f.scale.y * 100,
                        f.scale.z * 100, (f.at.z - f.scale.z / 2.0) * 100, why.c_str());
        }
      } else {
        one["id"] = static_cast<std::int64_t>(id);
      }
      boxes.push(std::move(one));
    };
    // 몸 위: 상자 가운데가 로봇 몸 (robot_body.hpp — costmap 의 footprint 와 같은 것, base_link) 안 — 진짜 물체의 가운데는 몸 안에 있을 수 없다.
    //   포인트 클라우드는 그리퍼만 가리고 몸 (차체 윗판) 은 그대로라 TSDF 에 21 × 16 cm 판으로 쌓였다 (2026-12-15). 몸에 붙은 물체는 가운데가 몸 밖이라 남는다
    const auto inside_body = [&](const Shape& sh) {
      const auto q = srf_engine::math::apply(base_from_map, srf_engine::msgs::Point{sh.at.x, sh.at.y, sh.at.z});
      return inside_footprint(footprint_, q.x, q.y);
    };
    std::vector<std::string> gone;
    std::erase_if(retired, [&](const Retired& r) { return stamp - r.at > kRetiredKeep; });
    if (fresh) {
      std::vector<char> matched(shapes.size(), 0);
      for (const auto& o : objects.markers) {
        Shape f;
        floor_box(o, f);
        const auto b = srf_engine::math::apply(base_from_map, srf_engine::msgs::Point{f.at.x, f.at.y, f.at.z});
        const double longest = f.scale.x;
        const auto cm = [](double v) { return std::to_string(static_cast<int>(std::round(v * 100))); };
        std::string why;
        // 손에 든 것 (손끝 10 cm 안 · 바닥에서 들렸다) 은 바닥 물체가 아니다 (사용자 2026-12-14). 바닥에 닿은 것 (아래 끝이 바닥 위 3 cm 안) 은 손끝이 가까워도 바닥 물체다 —
        //   내려다보는 주행 자세로 최근접 접근하면 손끝이 바닥 물체 10 cm 안에 와 lock on 물체를 걸러 마커가 지워졌다 (사용자 2026-12-15)
        const bool lifted = f.at.z - f.scale.z / 2.0 > 0.03;
        if (frame.tcp && lifted && std::hypot(b.x - frame.tcp->x, b.y - frame.tcp->y, b.z - frame.tcp->z) < 0.10) why = "손에 든 것";
        else if (map && !detector::on_floor(*map, f.at.x, f.at.y)) why = "벽 속";
        // 한쪽만 보인 캔은 반원통이라 짧은 변이 3~4 cm 로 나온다 (8×4×13 cm, 2026-12-16 실기) — 길쭉해야 (긴 변 > 짧은 변 3 배) 판 조각
        //   판 조각은 폭보다 훨씬 높다 (14×1×3 · 12×2×20) — 한쪽에서 본 누운 캔은 반원통이라 12×4×5 로 높이가 폭과 비슷해 판이 아니다 (콜라, 사용자 2026-12-16)
        else if (f.scale.y < 0.04 && f.scale.x > 3.0 * f.scale.y && f.scale.z > 2.0 * f.scale.y) why = "얇음 (" + cm(f.scale.y) + " cm — 벽 · 칸막이 조각)";  // 칸막이 판은 실기 TSDF 에서 3 cm 로 잡혔다 (2026-12-16). 물품은 누워도 짧은 변 5 cm 넘는다
        else if (std::any_of(bins.begin(), bins.end(), [&](const auto& z) {  // 회수통 구역 + 8 cm (테두리 · 바깥 벽은 구역 밖에 걸친다)
                   const double yaw = srf_engine::math::yaw_of(z.pose.orientation), dx = f.at.x - z.pose.position.x, dy = f.at.y - z.pose.position.y;
                   return std::abs(std::cos(yaw) * dx + std::sin(yaw) * dy) <= z.size.x / 2.0 + 0.08 && std::abs(-std::sin(yaw) * dx + std::cos(yaw) * dy) <= z.size.y / 2.0 + 0.08;
                 }))
          why = "회수통 둘레";
        else if (inside_body(f)) why = "로봇 몸 안";
        else if (longest < cfg.min_footprint) why = "작음 (긴 변 " + cm(longest) + " cm)";
        else if (cfg.max_footprint > 0.0 && longest > cfg.max_footprint) why = "큼 (긴 변 " + cm(longest) + " cm)";
        else if (f.scale.z < cfg.min_height) why = "낮음 (" + cm(f.scale.z) + " cm)";
        // 납작하고 긴 것 (높이 3.5 cm 아래 · 긴 변 16 cm 넘게) 은 물품이 아니다 — 누운 페트 · 캔도 5 cm 넘게 높고, 찌그러진 종이팩은 10 cm 쯤이다.
        //   출발 자리 바닥 · 테이프 자국이 36 × 9 × 2 cm 로 잡혀 미션이 그리로 가 lock on 을 잃었다 (seed 3, 2026-12-16)
        //   실기 바닥 요철 (위치 · 카메라 자세 오차) 은 46×11×4 cm 처럼 4 cm 까지 솟아 5 cm 로 올렸다 (2026-12-16) — 누운 페트 · 캔은 6 cm 넘는다
        //   YOLO 겹침을 요구하면 (실기) 끈다: 실기 누운 페트 (17×7×5) · 말차 종이팩 (22×8×4) 이 TSDF 에서 윗면이 깎여 이 규칙에 걸렸다 — 바닥 판은 YOLO 가 거른다 (2026-12-16)
        else if (!cfg.require_yolo && f.scale.z < 0.05 && longest > 0.16) why = "납작하고 김 (" + cm(longest) + " × " + cm(f.scale.z) + " cm)";
        else if (cfg.max_marker_height > 0.0 && f.scale.z > cfg.max_marker_height) why = "높음 (" + cm(f.scale.z) + " cm)";
        if (!why.empty() && std::hypot(f.at.x - shape_lock_at_.position.x, f.at.y - shape_lock_at_.position.y) < 0.15)  // lock on 자리 둘레를 거르면 까닭을 남긴다
          logger().info("ObjectDetector: [형태] lock on 자리 둘레 물체를 거른다: %s (%.2f, %.2f)", why.c_str(), f.at.x, f.at.y);
        if (!why.empty()) {
          note(f, why, -1);
          // 이미 있는 마커 자리면 (판정이 흔들리는 까닭 — 몸 안 · 얇음 · 작음 · 낮음 …) 그 마커는 산 것으로 둔다: 자리 · 크기는 예전 그대로, 본 시각만.
          //   손에 든 것 (집었다) · 벽 속 · 회수통 둘레 는 그 물체가 아니다
          const bool hard = why == "손에 든 것" || why == "벽 속" || why == "회수통 둘레";
          if (!hard)
            for (std::size_t k = 0; k < shapes.size(); ++k)
              if (!matched[k] && (std::hypot(shapes[k].at.x - f.at.x, shapes[k].at.y - f.at.y) < 0.10 || inside_of(shapes[k], f.at.x, f.at.y, 0.02))) {
                matched[k] = 1;
                shapes[k].last_seen = stamp;
                break;
              }
          continue;
        }
        // 같은 물체: 가운데가 서로의 바닥 상자 안 (2 cm 여유) 이거나 10 cm 안 (lock on 한 것은 15 cm — 다가가 서거나 팔로 돌리면 상자가 크게 바뀐다),
        //   높이가 두 배 넘게 다르지 않다 — 가장 가까운 것
        std::string locked_name;
        {
          std::lock_guard<std::mutex> lock(shape_class_mutex_);
          locked_name = shape_lock_;
        }
        std::size_t best = shapes.size();
        double best_d = 1e9;
        for (std::size_t k = 0; k < shapes.size(); ++k) {
          if (matched[k]) continue;
          const double d = std::hypot(shapes[k].at.x - f.at.x, shapes[k].at.y - f.at.y);
          const double near = name_of(shapes[k]) == locked_name ? 0.15 : 0.10;
          const bool same = d < near || inside_of(shapes[k], f.at.x, f.at.y, 0.02) || inside_of(f, shapes[k].at.x, shapes[k].at.y, 0.02);
          const double ha = std::max(f.scale.z, 0.01), hb = std::max(shapes[k].scale.z, 0.01);
          if (same && std::max(ha, hb) <= 2.0 * std::min(ha, hb) && d < best_d) best_d = d, best = k;
        }
        if (best == shapes.size()) {  // 겹친 곳이 없으면 새로 재는 마커 중 가까운 것 (20 cm 안) 이 이어받는다
          double near = 0.20;
          for (std::size_t k = 0; k < shapes.size(); ++k)
            if (const double d = std::hypot(shapes[k].at.x - f.at.x, shapes[k].at.y - f.at.y); !matched[k] && stamp < shapes[k].fresh_until && d < near) near = d, best = k;
        }
        if (best == shapes.size()) {
          f.id = -1;
          {  // 지운 마커 자리면 되살린다 (가장 가까운 것, 높이 두 배 안)
            std::size_t found = retired.size();
            double near = 1e9;
            for (std::size_t r = 0; r < retired.size(); ++r) {
              const auto& old = retired[r].shape;
              const double d = std::hypot(old.at.x - f.at.x, old.at.y - f.at.y);
              const double ha = std::max(f.scale.z, 0.01), hb = std::max(old.scale.z, 0.01);
              if ((d < 0.10 || inside_of(old, f.at.x, f.at.y, 0.02)) && std::max(ha, hb) <= 2.0 * std::min(ha, hb) && d < near) near = d, found = r;
            }
            if (found < retired.size()) {
              auto& old = retired[found];
              f.id = old.shape.id, f.seen = old.shape.seen;
              std::lock_guard<std::mutex> lock(shape_class_mutex_);
              if (!old.votes.empty()) shape_votes_[name_of(f)] = old.votes;
              if (!old.klass.empty() && !shape_class_.count(name_of(f))) shape_class_[name_of(f)] = old.klass;
              logger().info("ObjectDetector: [형태] %s 되살린다 (%.2f, %.2f) — %.0f s 전에 지운 같은 자리, 본 번 수 %d · 종류 %s", name_of(f).c_str(), f.at.x, f.at.y,
                            stamp - old.at, f.seen, old.klass.empty() ? "-" : old.klass.c_str());
              retired.erase(retired.begin() + static_cast<std::ptrdiff_t>(found));
            }
          }
          if (f.id < 0) f.id = next_id++;
          {  // lock on 마커가 지워진 뒤 그 자리 (예전 상자 + 3 cm, 또는 15 cm 안) 에 새로 생기면 lock on 과 적어 둔 종류를 이어받는다
            std::lock_guard<std::mutex> lock(shape_class_mutex_);
            const bool lost = !shape_lock_.empty() && std::none_of(shapes.begin(), shapes.end(), [&](const Shape& s) { return name_of(s) == shape_lock_; });
            const double ly = srf_engine::math::yaw_of(shape_lock_at_.orientation), dx = f.at.x - shape_lock_at_.position.x, dy = f.at.y - shape_lock_at_.position.y;
            const bool inside = std::abs(std::cos(ly) * dx + std::sin(ly) * dy) <= shape_lock_size_.x / 2 + 0.03 + f.scale.x / 2 &&
                                std::abs(-std::sin(ly) * dx + std::cos(ly) * dy) <= shape_lock_size_.y / 2 + 0.03 + f.scale.y / 2;
            if (lost && (inside || std::hypot(dx, dy) < 0.15)) {
              logger().info("ObjectDetector: [형태] lock on 한 %s 가 없어졌다 → 같은 자리의 shape_%d 가 이어받는다", shape_lock_.c_str(), f.id);
              if (const auto it = shape_class_.find(shape_lock_); it != shape_class_.end()) shape_class_[name_of(f)] = it->second;
              shape_lock_ = name_of(f);
            }
          }
          if (f.seen == 0)
            logger().info("ObjectDetector: [형태] %s 새로 (%.2f, %.2f) %.0f×%.0f×%.0f cm", name_of(f).c_str(), f.at.x, f.at.y, f.scale.x * 100, f.scale.y * 100, f.scale.z * 100);
          shapes.push_back(f);
          matched.push_back(0);
        } else {
          const int id = shapes[best].id, seen = shapes[best].seen;
          shapes[best] = f;  // 자리 · 크기는 재구성이 지금 낸 그대로 (TSDF 가 여러 장을 모았다)
          shapes[best].id = id, shapes[best].seen = seen;
        }
        Shape& m = shapes[best];
        matched[best] = 1;
        m.last_seen = stamp;
        ++m.seen;
        note(m, "", m.id);
      }
      {  // 원인 찾기: lock on 한 물체가 이번에 안 맞았으면 재구성이 낸 것 중 그 자리에 가장 가까운 것을 남긴다 (1 s 에 한 번)
        std::string ln;
        srf_engine::msgs::Point lat;
        {
          std::lock_guard<std::mutex> lock(shape_class_mutex_);
          ln = shape_lock_, lat = shape_lock_at_.position;
        }
        const auto it = std::find_if(shapes.begin(), shapes.end(), [&](const Shape& sh) { return name_of(sh) == ln; });
        if (!ln.empty() && it != shapes.end() && it->last_seen < stamp && stamp - lock_debug_at_ > 1.0) {
          lock_debug_at_ = stamp;
          double best = 1e9;
          const srf_engine::msgs::MapMarker* near = nullptr;
          for (const auto& o : objects.markers)
            if (const double d = std::hypot(o.pose.position.x - lat.x, o.pose.position.y - lat.y); d < best) best = d, near = &o;
          if (near)
            logger().info("ObjectDetector: [형태] lock on %s 이 이번 재구성에 없다 — 가장 가까운 물체 %.0f cm 떨어짐 (%.2f, %.2f) %.0f×%.0f×%.0f cm (재구성 물체 %zu 개)", ln.c_str(),
                          best * 100, near->pose.position.x, near->pose.position.y, near->scale.x * 100, near->scale.y * 100, near->scale.z * 100, objects.markers.size());
          else
            logger().info("ObjectDetector: [형태] lock on %s 이 이번 재구성에 없다 — 재구성 물체가 하나도 없다", ln.c_str());
        }
      }
      // 재구성이 3 s 넘게 안 낸 물체는 지운다 (실기: WiFi 로 점구름이 2~3 Hz · 띄엄띄엄 와 1 s 면 같은 캔이 1.2 s 마다 지워졌다 다시 생겨 YOLO 이름이 안 붙었다, 2026-12-16) (TSDF 가 잊었다 — 치웠다 · 몸 안 · 걸렀다). lock on 한 것은 5 s 까지 둔다 —
      //   물체 바로 앞에 서면 잠깐 빠졌다 새 번호로 생겨 미션이 lock on 마커를 놓쳤다 (shape_24 → 27 → 30, 사용자 2026-12-15)
      std::string locked_now;
      {
        std::lock_guard<std::mutex> lock(shape_class_mutex_);
        locked_now = shape_lock_;
      }
      for (std::size_t k = shapes.size(); k-- > 0;)
        if (stamp - shapes[k].last_seen > (name_of(shapes[k]) == locked_now ? 5.0 : 3.0) && stamp >= shapes[k].fresh_until) {
          logger().info("ObjectDetector: [형태] %s 지운다%s — 재구성이 %.1f s 안 냈다 (%.2f, %.2f)", name_of(shapes[k]).c_str(), name_of(shapes[k]) == locked_now ? " (lock on)" : "",
                        stamp - shapes[k].last_seen, shapes[k].at.x, shapes[k].at.y);
          gone.push_back(name_of(shapes[k]));
          {
            Retired r{shapes[k], stamp, {}, {}};
            std::lock_guard<std::mutex> lock(shape_class_mutex_);
            if (const auto v = shape_votes_.find(name_of(shapes[k])); v != shape_votes_.end()) r.votes = v->second;
            if (const auto c = shape_class_.find(name_of(shapes[k])); c != shape_class_.end()) r.klass = c->second;
            retired.push_back(std::move(r));
          }
          shapes.erase(shapes.begin() + static_cast<std::ptrdiff_t>(k));
        }
    }
    {  // 화면 (3 m 안) 에 형태 마커가 있으면 YOLO 를 부른다 — 그 마커의 종류를 표로 모은다 (사용자 2026-12-15)
      const auto cam_map = srf_engine::math::apply(map_from_base, srf_engine::msgs::Point{frame.base_from_camera.translation.x, frame.base_from_camera.translation.y,
                                                                                         frame.base_from_camera.translation.z});
      shapes_in_view_ = std::any_of(shapes.begin(), shapes.end(), [&](const Shape& sh) {
        if (std::hypot(sh.at.x - cam_map.x, sh.at.y - cam_map.y, sh.at.z - cam_map.z) > 3.0) return false;
        const auto b = srf_engine::math::apply(base_from_map, srf_engine::msgs::Point{sh.at.x, sh.at.y, sh.at.z});
        const auto uv = detector::project(frame, srf_engine::msgs::Vector3{b.x, b.y, b.z});
        return uv && (*uv)[0] >= 0 && (*uv)[0] <= 1000 && (*uv)[1] >= 0 && (*uv)[1] <= 1000;
      });
    }
    srf_engine::msgs::MapMarkers out;
    std::map<int, std::string> hidden;  // 마커로 안 낸 것 — 이 회의 물체에도 "rejected" 로 (미션은 안 쓴다)
    for (const auto& m : shapes) {
      bool is_locked = false;
      {
        std::lock_guard<std::mutex> lock(shape_class_mutex_);
        is_locked = name_of(m) == shape_lock_;
      }
      if (m.seen < cfg.min_seen && !is_locked) hidden[m.id] = "덜 봄 (" + std::to_string(m.seen) + " 번)";  // lock on 을 이어받은 것은 숨기지 않는다
      srf_engine::msgs::Pose at;
      at.position = srf_engine::msgs::Point{m.at.x, m.at.y, m.at.z};
      at.orientation = srf_engine::math::from_yaw(m.yaw);
      if (!hidden.count(m.id) && cfg.require_yolo) {  // YOLO 표는 shape_at_ (바닥 상자) 로 센다 — 안 낸 마커도 자리를 적어 둬야 표가 모인다
        std::lock_guard<std::mutex> lock(shape_class_mutex_);
        shape_at_[name_of(m)] = {at, m.scale};
        if (!shape_votes_.count(name_of(m)) && name_of(m) != shape_lock_) hidden[m.id] = "YOLO 안 겹침";
      }
      if (hidden.count(m.id)) continue;
      srf_engine::msgs::MapMarker marker;
      marker.name = name_of(m);
      marker.kind = "dynamic";
      marker.owner = "object_detector";
      marker.persistent = false;
      marker.lifetime = 3.0;  // 회마다 다시 올린다 (0.2 s) — 검출기가 죽으면 3 s 뒤 map_marker 가 지운다
      marker.pose = at;
      marker.scale = m.scale;
      const auto mm = [](double v) { return std::to_string(std::round(v * 1000.0) / 1000.0).substr(0, 5); };
      marker.properties = {{"color", "#7cff7c"}, {"category", "shape"}, {"pose", m.scale.z > m.scale.x && m.scale.z > 0.08 ? "standing" : "lying"}, {"height", mm(m.scale.z)},
                           {"seen", std::to_string(m.seen)}};
      {
        std::lock_guard<std::mutex> lock(shape_class_mutex_);
        if (const auto it = shape_class_.find(marker.name); it != shape_class_.end()) marker.properties.push_back({"class", it->second});  // 종류 (YOLO 표 · 미션이 정했다)
        shape_at_[marker.name] = {marker.pose, marker.scale};
        if (marker.name == shape_lock_)  // lock on: 진한 초록 · 자리를 적어 둔다 (지워져도 그 자리에 새로 생기는 마커가 이어받게)
          marker.properties[0].value = "#0a8f2a", marker.properties.push_back({"locked", "yes"}), shape_lock_at_ = marker.pose, shape_lock_size_ = marker.scale;
      }
      out.markers.push_back(marker);
    }
    {  // 진단: 지도에 처음 올린 형태 마커 (미션이 "남은 마커가 없다" 일 때 언제 올라갔나 본다)
      static std::set<std::string> logged;
      for (const auto& marker : out.markers)
        if (logged.insert(marker.name).second) {
          std::string klass;
          for (const auto& kv : marker.properties)
            if (kv.key == "class") klass = kv.value;
          logger().info("ObjectDetector: [형태] %s 지도에 올림 (%.2f, %.2f) 종류 %s", marker.name.c_str(), marker.pose.position.x, marker.pose.position.y, klass.empty() ? "-" : klass.c_str());
        }
    }
    try {
      if (!out.markers.empty()) (void)call_service<srf_engine::msgs::MapMarkers, srf_engine::msgs::Bool>("map_marker/upsert", out);
    } catch (const std::exception& e) {
      logger().warn("ObjectDetector: map_marker 에 못 넣었다: %s", e.what());
    }
    {
      std::lock_guard<std::mutex> lock(shape_class_mutex_);
      for (const auto& name : gone)
        if (shape_at_.erase(name), shape_votes_.erase(name), name != shape_lock_) shape_class_.erase(name);  // lock on 한 것의 종류는 남긴다 — 같은 자리에 새로 생기는 마커가 이어받는다
    }
    for (const auto& name : gone) remove(name);
    if (!fresh) continue;  // object_detector/shapes 는 재구성이 새로 냈을 때만
    srf_engine::Json report = srf_engine::Json::object();
    report["stamp"] = stamp;
    if (frame.tcp)  // 손끝 사이가 깊이 영상에 비치는 자리 — 정렬 (미션) 이 쓴다
      if (const auto at = detector::project_depth(frame, *frame.tcp)) report["gripper"] = numbers({(*at)[0], (*at)[1]}, 0);
    srf_engine::Json kept = srf_engine::Json::array();
    for (auto one : boxes.as_array()) {
      if (one["id"].is_number() && !one["rejected"].is_string())
        if (const auto it = hidden.find(static_cast<int>(one["id"].as_int())); it != hidden.end()) one["rejected"] = it->second;
      kept.push(std::move(one));
    }
    report["shapes"] = std::move(kept);
    publish<srf_engine::msgs::String>("object_detector/shapes", srf_engine::msgs::String{report.dump()});
  }
  // 끝날 때 지우지 않는다 — 마커 수명 (3 s) 이 지나면 map_marker 가 지운다 (닫는 중에 서비스를 부르지 않게)
}

void ObjectDetectorNode::set_watch(bool on) {
  std::lock_guard<std::mutex> guard(watch_mutex_);
  if (watching_.load() == on) return;
  watching_.store(on);  // 보내는 스레드 (watchers_) 는 늘 떠 있다 — 켜져 있거나 화면에 형태 마커가 있을 때 보낸다
  publish_status("");
}

void ObjectDetectorNode::set_lock(std::optional<std::string> category) {
  std::lock_guard<std::mutex> lock(mutex_);
  lock_ = std::move(category);
}

void ObjectDetectorNode::publish_status(std::optional<std::string> error) {
  srf_engine::Json out = srf_engine::Json::object();
  out["watching"] = watching_.load();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    out["detect_url"] = srf_engine::http::shown_url(options_.detect_url);
    out["model"] = detect_model(options_.detect_url);  // 고른 검출기 모델 (없으면 "" — 검출 요청이 400)
    if (error) status_error_ = *error;
    out["error"] = status_error_;
    out["server"] = srf_engine::Json::parse(server_).value_or(srf_engine::Json());
    out["servers"] = srf_engine::Json::parse(servers_).value_or(srf_engine::Json::object());
    out["chosen"] = srf_engine::http::shown_url(server_base(options_.detect_url));  // 지금 쓰는 서버
    srf_engine::Json rate = srf_engine::Json::object(), round = srf_engine::Json::object();
    rate["realsense"] = rate_rs_.shown_rate;
    round["realsense"] = rate_rs_.shown_ms;
    out["rate"] = rate;
    out["round_ms"] = round;
    srf_engine::Json last = srf_engine::Json::object();
    {
      srf_engine::Json one = srf_engine::Json::object();
      one["at"] = rate_rs_.last_at_ms;
      one["ms"] = rate_rs_.last_ms;
      one["body"] = rate_rs_.last_body;
      last["realsense"] = one;
    }
    out["last"] = last;
    srf_engine::Json stats = srf_engine::Json::object();
    {
      srf_engine::Json one = srf_engine::Json::object();
      one["requests"] = static_cast<std::int64_t>(rate_rs_.requests);
      one["sent_kb"] = std::round(rate_rs_.sent_bytes / 1024.0);
      one["responses"] = static_cast<std::int64_t>(rate_rs_.responses);
      one["mean_ms"] = rate_rs_.responses ? std::round(rate_rs_.response_ms / static_cast<double>(rate_rs_.responses)) : 0.0;
      stats["realsense"] = one;
    }
    out["stats"] = stats;
  }
  publish<srf_engine::msgs::String>("object_detector/status", srf_engine::msgs::String{out.dump()}, srf_engine::QOS_LATCHED);
}

void ObjectDetectorNode::watch_loop() {
  std::string last_error;
  while (!closing_.load()) {
    if (!watching_.load() && !shapes_in_view_.load()) {  // 미션이 켠 것도 없고 화면에 형태 마커도 없다 — 검출기를 안 부른다
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }
    std::string error;
    const auto t0 = std::chrono::steady_clock::now();
    const bool done = look(error);
    const auto t1 = std::chrono::steady_clock::now();
    bool show = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto& r = rate_rs_;
      if (done) ++r.frames, r.round_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
      const double span = std::chrono::duration<double>(t1 - r.window).count();
      if (span >= 2.0) {  // 2 s 마다 장/s · 평균 왕복을 status 로
        r.shown_rate = std::round(r.frames / span * 10.0) / 10.0;
        r.shown_ms = r.frames ? std::round(r.round_ms / r.frames) : 0.0;
        r.frames = 0;
        r.round_ms = 0.0;
        r.window = t1;
        show = true;
      }
    }
    if (error != last_error) {  // 검출기가 끊기면 한 번만 알린다
      if (!error.empty()) logger().warn("ObjectDetector: [realsense] %s", error.c_str());
      last_error = error;
      show = true;
    }
    if (show) publish_status(error);
    if (!done) std::this_thread::sleep_for(std::chrono::milliseconds(error.empty() ? 10 : 500));
  }
}

bool ObjectDetectorNode::look(std::string& error) {
  const auto claimed_at = std::chrono::steady_clock::now();
  detector::Frame frame;
  std::optional<std::string> lock_on;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!(color_seen_ && depth_seen_)) return false;
    auto& r = rate_rs_;
    if (color_.header.stamp <= r.claimed) return false;  // 새 영상이 아직 없다 (또는 다른 스레드가 맡았다)
    r.claimed = color_.header.stamp;
    frame.color = color_;
    frame.depth = *std::min_element(depths_.begin(), depths_.end(), [&](const auto& a, const auto& b) {
      return std::abs(a.header.stamp - color_.header.stamp) < std::abs(b.header.stamp - color_.header.stamp);
    });
    lock_on = lock_;  // 트래킹이 쥔 트랙 id
  }
  frame.model = options_.camera;
  // 영상 시각의 TF (없으면 가장 최근) — 영상은 ~0.5 s 전이라 최신 TF 로 팔 · 그리퍼를 투영하면 팔이 움직일 때 튀었다 (노란 + 가 화면 밖까지)
  //   영상이 TF 보다 몇 ms 앞서면 그 시각 TF 가 올 때까지 (모두 합쳐 0.1 s 까지) 기다리고, 그래도 없으면 가장 최근 자세
  const auto tf_wait_until = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  const auto tf_at = [&](const std::string& parent, const std::string& child) {
    for (;;) {
      try {
        return tf_buffer_.lookup_transform(parent, child, frame.color.header.stamp).transform;
      } catch (const std::exception&) {
        if (std::chrono::steady_clock::now() >= tf_wait_until) return tf_buffer_.lookup_transform(parent, child).transform;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    }
  };
  bool has_tf = true;
  try {
    const auto at = [&](const std::string& child) { return tf_at("base_link", child); };
    frame.base_from_camera = at(options_.camera_frame);
    frame.base_from_depth = at(options_.depth_frame);
    frame.tcp = at("end_effector_link").translation;
    frame.gripper_z = frame.tcp->z;
  } catch (const std::exception&) {
    has_tf = false;  // TF 가 없으면 3D 없이 상자만 낸다
  }
  // 찍은 때 TF 묶음 → 요청 meta (서버가 그대로 돌려준다). 답이 오면 frame 에 든 이 값으로 마커를 찍는다
  if (has_tf) {
    try {
      frame.map_from_base = tf_at("map", "base_link");
    } catch (const std::exception&) {  // 지도 TF 가 아직 없다 (SLAM 시작 직후)
    }
  }
  srf_engine::Json meta = srf_engine::Json::object();
  meta["stamp"] = frame.color.header.stamp;
  if (has_tf) {
    const auto pose = [](const srf_engine::msgs::Transform& t) {
      srf_engine::Json j = srf_engine::Json::array();
      for (const double v : {t.translation.x, t.translation.y, t.translation.z, t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w}) j.push(v);
      return j;
    };
    srf_engine::Json tf = srf_engine::Json::object();  // [x, y, z, qx, qy, qz, qw]
    tf["base_link<-" + options_.camera_frame] = pose(frame.base_from_camera);
    if (frame.base_from_depth) tf["base_link<-" + options_.depth_frame] = pose(*frame.base_from_depth);
    if (frame.map_from_base) tf["map<-base_link"] = pose(*frame.map_from_base);
    if (frame.tcp) tf["base_link<-end_effector_link"] = pose(srf_engine::msgs::Transform{*frame.tcp, {0.0, 0.0, 0.0, 1.0}});
    meta["tf"] = tf;
  }
  const auto request = detector::detect_request(frame.color, std::nullopt, 0.0, 0.0, &meta);
  const auto sent = std::chrono::steady_clock::now();
  const double sent_at_ms = std::chrono::duration<double, std::milli>(std::chrono::system_clock::now().time_since_epoch()).count();
  const std::string url = detect_url();
  const auto response = srf_engine::http::post(url, request.content_type, request.body, options_.detect_timeout);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto& r = rate_rs_;
    ++r.requests;
    r.sent_bytes += static_cast<double>(request.body.size());
    r.last_at_ms = sent_at_ms, r.last_ms = std::round(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - sent).count());
    r.last_body = !response.body.empty() ? srf_engine::http::without_query(response.body, url).substr(0, 8192) : "(응답 없음) " + response.error;
    if (response.ok) ++r.responses, r.response_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - sent).count();
  }
  if (!response.ok) {
    error = "검출기 서버(" + srf_engine::http::shown_url(url) + "): " + (response.error.empty() ? "http " + std::to_string(response.status) : response.error);
    return false;
  }
  auto seen = detector::parse_detect_reply(response.body, error);  // 답은 온 그대로 읽고, 밖으로 나가는 글에서만 가린다
  if (!seen) return error = srf_engine::http::without_query(error, url), false;
  if (frame.color.width > 0 && frame.color.height > 0)  // 서버 윤곽은 영상 px → 다른 좌표처럼 0~1000
    for (auto& d : seen->objects)
      for (const auto& p : d.raw["polygon"].as_array())
        if (p.is_array() && p.as_array().size() >= 2)
          d.polygon.push_back({p.as_array()[0].as_double() * 1000.0 / frame.color.width, p.as_array()[1].as_double() * 1000.0 / frame.color.height});
  // 검출이 어디서 버려지나 (2 s 에 한 번): 서버가 준 것 → 시뮬 무작위 버림 → 그리퍼 마스크 → 클래스 거르기 뒤에 남은 것
  static double yolo_said = -1e9;
  const double yolo_now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  const bool yolo_say = !seen->objects.empty() && yolo_now - yolo_said > 2.0;
  const auto yolo_list = [&](const std::vector<detector::Detection>& list) {
    std::string text;
    for (const auto& d : list)
      text += (text.empty() ? "" : ", ") + d.label + " [" + std::to_string(static_cast<int>(d.bbox[0])) + "," + std::to_string(static_cast<int>(d.bbox[1])) + "," +
              std::to_string(static_cast<int>(d.bbox[2])) + "," + std::to_string(static_cast<int>(d.bbox[3])) + "]";
    return text.empty() ? std::string("없음") : text;
  };
  const std::string yolo_raw = yolo_say ? yolo_list(seen->objects) : std::string();
  // 시뮬레이터만: 실기 검출처럼 늦게 · 덜 · 헷갈리게 (실기 2026-12-08 측정 — simulator/main.cpp)
  if (options_.item_drop_rate > 0.0 || options_.item_flip_rate > 0.0) {
    thread_local std::mt19937 rng(static_cast<std::uint32_t>(std::hash<std::thread::id>{}(std::this_thread::get_id())));
    std::uniform_real_distribution<double> u(0.0, 1.0);
    static const std::array<std::string, 3> kItems{"can", "pet", "paper"};
    std::vector<detector::Detection> kept;
    for (auto& d : seen->objects) {
      const auto it = std::find(kItems.begin(), kItems.end(), d.category);
      if (it != kItems.end()) {
        if (u(rng) < options_.item_drop_rate) continue;
        if (u(rng) < options_.item_flip_rate) d.category = kItems[(static_cast<std::size_t>(it - kItems.begin()) + 1 + (u(rng) < 0.5 ? 0 : 1)) % 3];
      }
      kept.push_back(std::move(d));
    }
    seen->objects = std::move(kept);
  }
  // 손목 RealSense 에 비친 자기 그리퍼: 지금 벌림의 측정 다각형 안에 대부분 든 검출은 버린다 — 발행하지 않는다 (viz 에는 ignore_mask 다각형만)
  std::vector<detector::Polygon> ignore;
  double ignore_grip = 0.0;
  if (has_tf && !gripper_mask_.empty()) {
    try {
      const double grip = tf_at("link5", "gripper_left_link").translation.y - 0.021;  // URDF: 관절 원점 y 0.021, 축 +y
      ignore = gripper_mask_.at(grip);
      ignore_grip = grip;
      std::erase_if(seen->objects, [&](const detector::Detection& d) {  // 윤곽이 있으면 윤곽 안만 센다
        const double cover = detector::covered(d.bbox, ignore, d.polygon);
        if (yolo_say && cover >= ignore_realsense_.mask_cover)
          logger().info("ObjectDetector: [YOLO] %s 버림 — 그리퍼 마스크가 %.0f %% 덮음 (그리퍼 벌림 %.1f mm)", d.label.c_str(), cover * 100, grip * 1000);
        return cover >= ignore_realsense_.mask_cover;
      });
    } catch (const std::exception&) {
    }
  }
  // 클래스별: 너무 작은 상자 (먼 · 헛 검출) · 버리기로 한 클래스도 버린다
  std::erase_if(seen->objects, [&](const detector::Detection& d) { return ignore_realsense_.drop(d.category, d.label, (d.bbox[2] - d.bbox[0]) * (d.bbox[3] - d.bbox[1])); });
  if (yolo_say) {
    yolo_said = yolo_now;
    if (seen->objects.empty()) logger().info("ObjectDetector: [YOLO] 서버 %s → 다 버렸다", yolo_raw.c_str());  // 남은 게 있으면 조용히
  }
  if (options_.min_latency > 0.0) std::this_thread::sleep_until(claimed_at + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(options_.min_latency)));

  std::vector<Sighting> sightings;  // 이 영상의 물품·박스 (base_link) → 지도 마커
  std::vector<srf_engine::Json> objects;   // seen 의 objects — 트랙 id 를 붙인 뒤 싣는다
  srf_engine::Json out = srf_engine::Json::object();
  out["camera"] = "realsense";
  out["stamp"] = frame.color.header.stamp;
  // 팔 링크를 화면 좌표 (0~1000) 로: 링크 원점 사이를 8 점씩 — 검출 상자가 팔 위에 앉았는지 본다
  std::vector<std::array<double, 2>> arm_pixels;
  if (has_tf) {
    static const std::array<const char*, 5> kChain{"link2", "link3", "link4", "link5", "end_effector_link"};
    std::vector<srf_engine::msgs::Vector3> joints;
    try {
      for (const auto* link : kChain) joints.push_back(tf_at("base_link", link).translation);
      for (const auto* finger : {"gripper_left_link", "gripper_right_link"}) {
        const auto f = tf_at("base_link", finger).translation;
        for (int k = 0; k <= 8; ++k) {
          const double s = k / 8.0;
          const srf_engine::msgs::Vector3 p{joints.back().x + s * (f.x - joints.back().x), joints.back().y + s * (f.y - joints.back().y), joints.back().z + s * (f.z - joints.back().z)};
          if (const auto at = detector::project(frame, p)) arm_pixels.push_back(*at);
        }
      }
      for (std::size_t i = 1; i < joints.size(); ++i)
        for (int k = 0; k <= 8; ++k) {
          const double s = k / 8.0;
          const srf_engine::msgs::Vector3 p{joints[i - 1].x + s * (joints[i].x - joints[i - 1].x), joints[i - 1].y + s * (joints[i].y - joints[i - 1].y), joints[i - 1].z + s * (joints[i].z - joints[i - 1].z)};
          if (const auto at = detector::project(frame, p)) arm_pixels.push_back(*at);
        }
    } catch (const std::exception&) {
    }
  }
  // 박스 자리 (이 장): 자기 팔 위가 아닌 obstacle 검출마다. 상자 아래 끝의 바닥 투영 + 반 깊이. 화면 가장자리에 잘린 상자는 아래 끝이 박스 끝이 아니라
  //   (31 cm 까지 틀렸다, 2026-12-10 시뮬) depth 덩어리 (바닥 위 45 cm 까지) 가운데 (보이는 면에서 시선 쪽으로 반 깊이) 로, 덩어리도 박스만 하지 않으면 버린다
  //   solid: 덩어리가 박스만 하다 (폭 12 cm · 높이 16 cm 넘음) — 물품을 박스로 부른 것이 아니다
  struct BoxSpot {
    srf_engine::msgs::Vector3 at;
    double ray = 0.0;
    bool solid = false;
  };
  const auto on_arm = [&](const detector::Detection& d) {
    // 자기 팔·그리퍼: TF 로 팔 링크 (link2 → … → 손끝 · 두 손가락) 를 화면에 그려 그 선 위 점이 상자 안에 둘 넘게 들면 버린다
    //   (실기 2026-12-08: 앞으로 뻗은 팔을 박스로 불러 마커가 로봇을 따라다녔다 — 사용자: "TF 확인해서 매니퓰레이터 · 그리퍼는 알아서 걸러라")
    return std::count_if(arm_pixels.begin(), arm_pixels.end(), [&](const auto& a) { return a[0] >= d.bbox[0] && a[0] <= d.bbox[2] && a[1] >= d.bbox[1] && a[1] <= d.bbox[3]; }) >= 2;
  };
  std::map<const detector::Detection*, std::optional<BoxSpot>> box_spots;
  if (has_tf) {
    const auto camera = frame.base_from_camera.translation;
    for (const auto& d : seen->objects) {
      if (d.category != "obstacle" || on_arm(d)) continue;
      auto& spot = box_spots[&d];
      const auto shape = detector::locate_shape(frame, d.bbox, 0.10, 0.45);
      const bool solid = shape && shape->pixels > 0 && (std::max(shape->footprint[0], shape->footprint[1]) >= 0.12 || 2.0 * shape->center.z + 0.02 >= 0.16);  // center.z = (윗면 + 바닥) / 2
      if (d.bbox[0] > 5.0 && d.bbox[2] < 995.0 && d.bbox[3] < 995.0) {  // 다 보인다: 아래 끝이 박스 끝 (depth 덩어리 가운데보다 맞다 — 시뮬 중앙값 1.5 vs 5 cm)
        if (const auto floor = detector::floor_point(frame, 0.5 * (d.bbox[0] + d.bbox[2]), d.bbox[3])) {
          const double ray = std::atan2(floor->y - camera.y, floor->x - camera.x);
          spot = BoxSpot{{floor->x + 0.10 * std::cos(ray), floor->y + 0.10 * std::sin(ray), 0.1025}, ray, solid};
        }
      } else if (solid) {
        spot = BoxSpot{{shape->center.x, shape->center.y, 0.1025}, std::atan2(shape->center.y - camera.y, shape->center.x - camera.x), true};
      }
    }
  }
  // 이 장의 박스 위 물품: 상자 대부분 (60 %) 이 박스 상자 안이고 3D 가 그 박스 20 cm 안 — 박스 모서리를 pet · paper 로 부른 것 (2026-12-10 시뮬: 박스 위 헛 물품 마커 6번 중 5번)
  const auto on_box = [&](const detector::Detection& d, const srf_engine::msgs::Vector3& at) {
    return std::any_of(box_spots.begin(), box_spots.end(), [&](const auto& kv) {
      const auto& b = kv.first->bbox;
      const double w = std::max(0.0, std::min(d.bbox[2], b[2]) - std::max(d.bbox[0], b[0])), h = std::max(0.0, std::min(d.bbox[3], b[3]) - std::max(d.bbox[1], b[1]));
      return kv.second && w * h >= 0.6 * d.area() && std::hypot(at.x - kv.second->at.x, at.y - kv.second->at.y) < 0.20;
    });
  };
  for (const auto& d : seen->objects) {
    srf_engine::Json o = d.raw.is_object() ? d.raw : srf_engine::Json::object();  // 서버가 낸 것은 다 싣고, 엔진이 아는 것 (상자 · 3D …) 은 아래에서 덮는다
    if (!d.polygon.empty()) {  // 0~1000 (서버 raw 의 px 를 덮는다)
      srf_engine::Json polygon = srf_engine::Json::array();
      for (const auto& p : d.polygon) polygon.push(numbers({p[0], p[1]}, 1));
      o["polygon"] = std::move(polygon);
    }
    o["category"] = d.category;
    o["label"] = d.label;
    o["bbox"] = box_json(d.bbox);
    if (d.image_angle_deg) {  // 화면 속 긴 축 (도) — 기울기
      o["angle"] = *d.image_angle_deg;
      o["angle_confidence"] = d.image_angle_confidence;
    }
    const bool item = d.category == "can" || d.category == "pet" || d.category == "paper";
    // 깊이로 3D (RealSense 물품): 바닥 위 덩어리의 중심 · 긴 축 · 크기
    if (has_tf && item) {
      if (const auto shape = detector::locate_shape(frame, d.bbox, kItemRadius)) {
        o["base"] = numbers({shape->center.x, shape->center.y, shape->center.z}, 3);
        // 상자 가운데를 물체 중심 높이 수평면에 투영한 자리 (base_link) — 투명 페트는 깊이가 끝 (뚜껑 · 라벨) 조각만 나와 가운데가 8 cm 틀렸다, 컬러 상자는 병 전체 (사용자 2026-12-14)
        if (const auto fp = detector::floor_point(frame, 0.5 * (d.bbox[0] + d.bbox[2]), 0.5 * (d.bbox[1] + d.bbox[3]), std::max(0.0, shape->center.z)))
          o["base_bbox"] = numbers({fp->x, fp->y, fp->z}, 3);
        Sighting s{d.category, d.label, shape->center, 0.0, {}, static_cast<int>(objects.size())};
        if (shape->pixels > 0) {
          o["axis_yaw"] = std::round(shape->axis_yaw / kDeg * 10.0) / 10.0;
          o["elongation"] = std::round(shape->elongation * 100.0) / 100.0;
          o["size"] = numbers({shape->footprint[0], shape->footprint[1]}, 3);
          s.yaw = shape->axis_yaw;
          const double w = std::clamp(shape->footprint[0], 0.03, 0.25);
          s.scale = {w, shape->elongation > 1.5 ? std::max(0.03, w / shape->elongation) : w, std::clamp(shape->footprint[1], 0.03, 0.25)};
        }
        // 서 있나 누웠나 (사용자 2026-12-11: 마커에 방향까지): 덩어리 가운데 높이로 윗면 (base_link 바닥 -0.01) — 8 cm 넘으면 서 있다 (캔 선 10 · 누움 5 cm)
        s.pose = 2.0 * shape->center.z + 0.01 >= kStandingTopM ? "standing" : "lying";
        o["pose"] = s.pose;
        if (shape->pixels > 0 && shape->elongation >= kLyingElongation) {  // depth 덩어리가 길쭉하다 — 그 긴 축
          s.yaw_known = true;
          s.length = std::max(shape->footprint[0], shape->footprint[1]);
        } else if (s.pose == "lying" && d.image_angle_deg && d.image_angle_confidence >= kAngleConfidenceMin) {
          // 덩어리로 못 잼 → 검출 모델의 화면 각도를 물체 높이 바닥면으로 투영 (상자 가운데와 그 축으로 30 화소 옮긴 점)
          const double a = *d.image_angle_deg * kDeg, cx = 0.5 * (d.bbox[0] + d.bbox[2]), cy = 0.5 * (d.bbox[1] + d.bbox[3]);
          const double w = std::max(1.0, static_cast<double>(frame.color.width)), h = std::max(1.0, static_cast<double>(frame.color.height));
          const auto f0 = detector::floor_point(frame, cx, cy, shape->center.z);
          const auto f1 = detector::floor_point(frame, cx + 30.0 * std::cos(a) * 1000.0 / w, cy + 30.0 * std::sin(a) * 1000.0 / h, shape->center.z);
          if (f0 && f1) s.yaw = std::atan2(f1->y - f0->y, f1->x - f0->x), s.yaw_known = true;
        }
        if (s.yaw_known) o["axis_yaw"] = std::round(s.yaw / kDeg * 10.0) / 10.0;
        // 물품이 이렇게 클 수 없다 (박스를 잘못 본 것) · 이 장의 박스 위 — 마커로는 올리지 않는다
        if (on_box(d, shape->center)) {
          o["on_box"] = true;
          if (yolo_say) logger().info("ObjectDetector: [YOLO] %s 자리 못 씀 — 박스 위", d.label.c_str());
        } else if (std::max(shape->footprint[0], shape->footprint[1]) <= kItemMaxSize) {
          sightings.push_back(s);
        } else if (yolo_say) {
          logger().info("ObjectDetector: [YOLO] %s 자리 못 씀 — 깊이 덩어리 %.0f × %.0f cm 가 물품보다 크다 (%.0f cm 까지)", d.label.c_str(), shape->footprint[0] * 100,
                        shape->footprint[1] * 100, kItemMaxSize * 100);
        }
      } else if (yolo_say) {
        logger().info("ObjectDetector: [YOLO] %s 자리 못 씀 — 상자 안 깊이에서 바닥 위 덩어리를 못 찾았다", d.label.c_str());
      }
    } else if (has_tf && d.category == "obstacle") {
      //   물품은 팔 위여도 빼지 않는다 (쥐려는 것이 손가락 사이에 있다) — 박스만 거른다 (on_arm → box_spots 에 없다)
      const auto spot = box_spots.find(&d);
      if (spot == box_spots.end()) continue;
      if (spot->second) {
        Sighting s{d.category, d.label, spot->second->at, spot->second->ray, {0.20, 0.30, 0.205}, static_cast<int>(objects.size()), spot->second->solid};  // 박스 20 x 30 x 20.5 cm (실측)
        o["base"] = numbers({s.at.x, s.at.y, s.at.z}, 3);
        sightings.push_back(s);
      }
    }
    objects.push_back(std::move(o));
  }
  out["ignore_mask"] = srf_engine::Json::array();  // 다각형마다 [[u, v], ...] (0~1000)
  out["ignore_grip_mm"] = std::round(ignore_grip * 10000.0) / 10.0;  // 그때 그리퍼 벌림 — viz 라벨
  for (const auto& poly : ignore) {
    srf_engine::Json p = srf_engine::Json::array();
    for (const auto& q : poly) p.push(numbers({q[0], q[1]}, 0));
    out["ignore_mask"].push(std::move(p));
  }
  out["tags"] = srf_engine::Json::array();
  for (const auto& t : seen->tags) {
    srf_engine::Json o = srf_engine::Json::object();
    o["id"] = static_cast<std::int64_t>(t.id);
    o["bbox"] = box_json(t.bbox);
    out["tags"].push(std::move(o));
  }
  if (has_tf) {
    try {  // 그리퍼 끝이 화면에 비친 자리 (카메라는 그리퍼 옆에 있다)
      const auto tcp = *frame.tcp;  // 찍은 때 TF 묶음
      if (const auto at = detector::project(frame, tcp)) out["gripper"] = numbers({(*at)[0], (*at)[1]}, 0);
    } catch (const std::exception&) {
    }
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto& r = rate_rs_;
    if (frame.color.header.stamp <= r.published) return true;  // 뒤에 찍힌 영상의 답이 먼저 나갔다 — 옛 답은 버린다
    r.published = frame.color.header.stamp;
  }
  MarkUpdate marks;
  if (has_tf) marks = update_marks(frame, sightings, ignore, objects);
  out["objects"] = srf_engine::Json::array();
  for (auto& o : objects) {
    if (lock_on && o["track"].is_object() && std::to_string(o["track"]["id"].as_int(-1)) == *lock_on) o["locked"] = true;  // viz LOCK
    out["objects"].push(std::move(o));
  }
  std::string seen_text = out.dump();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    seen_json_ = seen_text;
  }
  publish<srf_engine::msgs::String>("object_detector/seen", srf_engine::msgs::String{std::move(seen_text)});
  if (!marks.tracks.empty()) publish<srf_engine::msgs::String>("object_detector/tracks", srf_engine::msgs::String{marks.tracks}, srf_engine::QOS_LATCHED);
  // YOLO 트랙은 지도 마커 (item_* · box_*) 로 올리지 않는다 (사용자 2026-12-13): YOLO 는 집기 전에 무슨 물건인지 확인하는 데만 쓴다.
  //   물체 자리 · 모양은 깊이 형태 마커 (shape_*, shape_loop) 가 맡는다. 트랙 목록 (object_detector/tracks) · 화면 검출 (seen) 은 그대로 — 트래킹이 쓴다
  return true;
}

// 이 영상의 검출 (base_link, 영상 시각) → 지도 (영상 시각의 map←base_link) → 트랙 (마커) 합치기 → map_marker 에 바로 (휘발성)
ObjectDetectorNode::MarkUpdate ObjectDetectorNode::update_marks(const detector::Frame& frame, std::vector<Sighting> sightings,
                                                        const std::vector<detector::Polygon>& ignore, std::vector<srf_engine::Json>& objects) {
  MarkUpdate result;
  if (!frame.map_from_base) return result;  // 지도 TF 가 아직 없다 (SLAM 시작 직후)
  const srf_engine::msgs::Transform map_from_base = *frame.map_from_base;  // 찍은 때 TF 묶음 (보낼 때 찍어 둔 것)
  const srf_engine::msgs::Vector3 tcp = frame.tcp.value_or(srf_engine::msgs::Vector3{0.0, 0.0, 10.0});
  const double base_yaw = srf_engine::math::yaw_of(map_from_base.rotation);
  std::vector<srf_engine::msgs::MapZone> bins, cells;
  std::optional<srf_engine::msgs::OccupancyGrid> map;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& z : markers_.zones) {
      if (z.kind == "bin") bins.push_back(z);
      if (z.kind == "cell") cells.push_back(z);
    }
    map = map_;
  }
  // 벽 칸에 겹치거나, 어느 cell 구역에도 없으면 (벽 너머 — 지도 바깥쪽은 빈 칸으로 칠해져 있다) 버린다
  const auto off_floor = [&](double x, double y) {
    if (map && !detector::on_floor(*map, x, y)) return true;
    // cell 둘레 25 cm 까지는 둔다 — 회수통 앞 (cell 밖 · 벽 안) 으로 밀려난 물품까지 버려 못 찾았다 (seed 4)
    return !cells.empty() && std::none_of(cells.begin(), cells.end(), [&](const auto& z) {
      const double yaw = srf_engine::math::yaw_of(z.pose.orientation), dx = x - z.pose.position.x, dy = y - z.pose.position.y;
      const double u = std::cos(yaw) * dx + std::sin(yaw) * dy, v = -std::sin(yaw) * dx + std::cos(yaw) * dy;
      return std::abs(u) <= z.size.x / 2.0 + 0.25 && std::abs(v) <= z.size.y / 2.0 + 0.25;
    });
  };
  const auto to_map = [&](Sighting& s) {
    const auto p = srf_engine::math::apply(map_from_base, srf_engine::msgs::Point{s.at.x, s.at.y, s.at.z});
    s.at = {p.x, p.y, s.at.z};
    s.yaw += base_yaw;
  };
  const auto in_bin = [&](const Sighting& s, double margin) {
    return std::any_of(bins.begin(), bins.end(), [&](const auto& z) {
      if (margin <= 0.0) return srf_map::zone_contains(z, s.at.x, s.at.y);
      return std::hypot(s.at.x - z.pose.position.x, s.at.y - z.pose.position.y) < margin;
    });
  };
  std::vector<srf_engine::msgs::Vector3> boxes, items;  // 이미 올린 박스 · 물품 마커 자리
  {
    std::lock_guard<std::mutex> guard(marks_mutex_);
    for (const auto& m : marks_)
      if (m.seen >= 3 && m.name.empty()) (m.category == "obstacle" ? boxes : items).push_back(m.at);  // 세 번 넘게 본 것만
  }
  static double vote_said = -1e9;  // 표 단계 로그 (2 s 에 한 번) — 검출이 형태 마커 표가 되는지
  const double vote_now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  const bool vote_say = vote_now - vote_said > 2.0;
  if (vote_say) vote_said = vote_now;
  const auto dropped = [&](const Sighting& s, const char* why) {
    if (vote_say) logger().info("ObjectDetector: [YOLO 표] %s 버림 — %s", s.label.c_str(), why);
  };
  std::vector<Sighting> keep;
  for (auto s : sightings) {
    // 깊이로 잰 크기가 상자만 하면 물품이 아니다 (seed 8: 골판지 상자 21×21×25 cm 를 paper 로 불러 lock on 을 열 번 넘게 했다) — 물품은 페트 서 있어도 높이 ~15 cm
    if (s.category != "obstacle" && (std::max(s.scale.x, s.scale.y) > 0.16 || s.scale.z > 0.22)) s.category = "obstacle";
    bool item = s.category != "obstacle";
    const auto& b = s.at;  // 아직 base_link
    if (b.x > -0.217 && b.x < 0.09 && std::abs(b.y) < 0.16) { dropped(s, "로봇 몸 위"); continue; }  // 로봇 몸 위 (상판에 떨어진 것 · 자기 몸)
    if (item && std::hypot(b.x - tcp.x, b.y - tcp.y) < 0.10) { dropped(s, "그리퍼 10 cm 안"); continue; }  // 그리퍼에 쥔 것 · 쥐려는 것
    to_map(s);
    // 박스 마커 20 cm 안의 물품은 박스를 물품으로 부른 것이다 (검출기 v11: 박스 둘레에 paper 헛마커가 생겼다 지워졌다 — seed 20 에서 7번 lock on 헛수고,
    //   2026-12-10: 박스 모서리를 pet · paper 로 — 종류 가리지 않는다). paper 는 골판지라 박스로 센다, 다른 것은 버린다. 12 cm 로는 헛마커가 14~19 cm 에 남았다 (seed 22)
    if (item && std::any_of(boxes.begin(), boxes.end(), [&](const auto& o) { return std::hypot(s.at.x - o.x, s.at.y - o.y) < 0.20; })) {
      if (s.category != "paper") { dropped(s, "박스 마커 20 cm 안"); continue; }
      s.category = "obstacle";
      item = false;
    }
    // 물품 마커 15 cm 안의 박스는 그 물품을 박스로 부른 것이다 (2026-12-09 시뮬: 캔 자리에 box_8 이 섰다 — 앞에 박스가 없다).
    //   depth 덩어리가 박스만 하면 (solid) 박스가 맞다 — 그 물품 마커가 박스 위 헛것 (아래에서 지운다). 예전엔 박스 검출을 버려 박스 트랙이 끊겼다
    if (!item && !s.solid && std::any_of(items.begin(), items.end(), [&](const auto& o) { return std::hypot(s.at.x - o.x, s.at.y - o.y) < 0.15; })) continue;
    if (off_floor(s.at.x, s.at.y)) { dropped(s, "지도 밖 · 벽 속"); continue; }  // 지도 밖 · 벽 속 (깊이 헛것 · 벽 너머)
    if (item && in_bin(s, 0.0)) { dropped(s, "회수통 안"); continue; }  // 회수통 안 (이미 넣은 것)
    keep.push_back(s);
  }
  {  // YOLO 종류를 형태 마커에 표로 (사용자 2026-12-16 "3D 마커 물체가 YOLO 로 종류가 나오면 그 횟수를 적어 두고 가장 많이 나온 것"):
    //   어느 마커인가 = 마커 가운데를 이 영상에 비춘 자리가 YOLO 상자 안 (여럿이면 상자 가운데에 가장 가까운 것). 깊이 덩어리로 자리를 재지 않는다 —
    //   벽 옆 캔은 상자 안 깊이에 벽까지 들어 9×29 cm 로 재져 버려져 표가 하나도 안 들어갔다. 한 장에 마커마다 한 표.
    //   lock on 한 것은 미션 (접근(depth)) 이 가까이서 센다 — 건드리지 않는다
    std::lock_guard<std::mutex> lock(shape_class_mutex_);
    std::set<std::string> voted;
    const auto base_from_map_now = srf_engine::math::inverse(map_from_base);
    for (const auto& o : objects) {
      const std::string category = o["category"].as_string();
      if (category != "can" && category != "pet" && category != "paper" && category != "obstacle") continue;
      const auto& bb = o["bbox"];
      if (!bb.is_array() || bb.as_array().size() < 4) continue;
      const double u0 = bb.as_array()[0].as_double(), v0 = bb.as_array()[1].as_double(), u1 = bb.as_array()[2].as_double(), v1 = bb.as_array()[3].as_double();
      const std::string* best = nullptr;
      double near = 1e9;
      for (const auto& [name, at] : shape_at_) {
        const auto b = srf_engine::math::apply(base_from_map_now, at.first.position);
        const auto uv = detector::project(frame, srf_engine::msgs::Vector3{b.x, b.y, b.z});
        if (!uv || (*uv)[0] < u0 || (*uv)[0] > u1 || (*uv)[1] < v0 || (*uv)[1] > v1) continue;
        if (const double d = std::hypot((*uv)[0] - 0.5 * (u0 + u1), (*uv)[1] - 0.5 * (v0 + v1)); d < near) near = d, best = &name;
      }
      const Sighting sv{category, o["label"].as_string(), {}, 0.0, {}, 0};
      const auto& s = sv;
      if (best == nullptr) {
        if (vote_say) logger().info("ObjectDetector: [YOLO 표] %s 상자 안에 비친 형태 마커가 없다", s.label.c_str());
        continue;
      }
      if (*best == shape_lock_ || !voted.insert(*best).second) continue;
      auto& v = shape_votes_[*best];
      ++v[s.category == "obstacle" ? "box" : s.category];
      const auto it = shape_class_.find(*best);
      std::string top = it != shape_class_.end() && v.count(it->second) ? it->second : std::string();  // 같은 표면 지금 종류
      for (const auto& [k, n] : v)
        if (top.empty() || n > v[top]) top = k;
      if (it == shape_class_.end() || it->second != top) {
        int second = 0;
        for (const auto& [k, n] : v)
          if (k != top) second = std::max(second, n);
        shape_class_[*best] = top;
        logger().info("ObjectDetector: [형태] %s 종류 = %s (YOLO %d 표 · 2 등 %d 표)", best->c_str(), top.c_str(), v[top], second);
      }
    }
  }
  const auto base_from_map = srf_engine::math::inverse(map_from_base);
  const auto camera = frame.base_from_camera.translation;
  std::lock_guard<std::mutex> guard(marks_mutex_);
  std::vector<std::string> off;  // 이미 올린 것 중 지도 밖 · 벽 속 (지도를 바꿨다 · 밀려 나갔다) · 로봇 몸 자리 → 지운다
  for (std::size_t k = marks_.size(); k-- > 0;) {
    if (!marks_[k].name.empty()) continue;  // 기억 마커는 자동으로 지우지 않는다
    // 몸이 지금 그 자리에 있으면 거기 물체는 없다 (밀어냈거나 헛것). 카메라 0.3 m 안 · 화면 밖이라 아래 놓침으로는 영영 안 지워졌다
    //   (실기 2026-12-09: 로봇 밑에 박스 마커가 남았다 — 사용자 "앞에 박스도 없는데 박스가 마커에 있네")
    const auto b = srf_engine::math::apply(base_from_map, marks_[k].at);
    const bool under_robot = b.x > -0.217 && b.x < 0.09 && std::abs(b.y) < 0.16;
    // depth 로 박스만 한 박스 검출 15 cm 안의 물품 마커는 박스 위 헛것
    const bool on_solid_box = marks_[k].category != "obstacle" && std::any_of(keep.begin(), keep.end(), [&](const Sighting& s) {
      return s.solid && s.category == "obstacle" && std::hypot(s.at.x - marks_[k].at.x, s.at.y - marks_[k].at.y) < 0.15;
    });
    if (!under_robot && !on_solid_box && !off_floor(marks_[k].at.x, marks_[k].at.y)) continue;
    off.push_back(detector::mark_name(marks_[k]));
    marks_.erase(marks_.begin() + static_cast<std::ptrdiff_t>(k));
  }
  // 실기 검출은 영상마다 깜빡인다 (3장 중 1장) — 장 수로 놓침을 세면 진짜 물체 마커가 지워졌다 생겼다를 되풀이했다 (9 분에 450 번).
  //   그래서 놓친 장은 depth 로 그 자리를 본다: 덩어리가 있으면 본 것, 바닥만 보이면 빈 자리 증거, 모르면 시간 · 본 비율로만 (object_marks.hpp)
  const double stamp = frame.color.header.stamp;
  const double aspect = frame.color.height > 0 ? static_cast<double>(frame.color.width) / frame.color.height : 16.0 / 9.0;
  const double focal = 1000.0 / (2.0 * std::tan(options_.camera.color_hfov_deg * kDeg / 2.0));  // m/거리 → 화면 가로 (0~1000)
  auto changes = detector::merge_marks(marks_, next_mark_id_, keep, [&](const detector::Mark& m) {
    // 보여야 할 자리: 화면 안 (가장자리 6 % 빼고) · 카메라에서 0.3 ~ 1.2 m (박스는 커서 2.0 m) · 그리퍼 마스크에 안 가림
    const auto p = srf_engine::math::apply(base_from_map, srf_engine::msgs::Point{m.at.x, m.at.y, m.at.z});
    const double distance = std::hypot(p.x - camera.x, p.y - camera.y);
    const bool box = m.category == "obstacle";
    const auto at = detector::project(frame, srf_engine::msgs::Vector3{p.x, p.y, p.z});
    if (!(at && (*at)[0] >= 60.0 && (*at)[0] <= 940.0 && (*at)[1] >= 60.0 && (*at)[1] <= 940.0 && distance >= 0.3 && distance <= (box ? 2.0 : 1.2)))
      return detector::View::hidden;
    // 화면에 비칠 상자 (TF 예측): 마커 크기를 거리로 화면에 — lock on 이 쓰던 덩어리 다시 찾기 창과 같은 여유 (0.65 배, 40 이상)
    const double hw = std::max(40.0, 0.65 * focal * std::max({m.scale.x, m.scale.y, box ? 0.20 : 0.06}) / distance), hh = hw * aspect;
    const std::array<double, 4> window{std::max(0.0, (*at)[0] - hw), std::max(0.0, (*at)[1] - hh), std::min(1000.0, (*at)[0] + hw), std::min(1000.0, (*at)[1] + hh)};
    const double masked = ignore.empty() ? 0.0 : detector::covered(window, ignore);
    if (masked >= ignore_realsense_.mask_cover) return detector::View::hidden;
    // 빈 바닥이라 말할 수 있는 창: 화면 안에 다 들고 그리퍼 마스크에 거의 (5 %) 안 걸린다 — 가장자리에 잘린 창 · 반쯤 가린 창은 물체가 창 밖에 있을 수 있다
    //   (2026-12-10 시뮬: 돌 때 · 화면 가장자리에서 진짜 물품 마커가 지워졌다)
    //   그런 창은 안 보이는 것으로 친다 (놓침 시간도 세지 않는다 — 검출기도 잘린 물체는 못 본다)
    if (!((*at)[0] - hw >= 0.0 && (*at)[1] - hh >= 0.0 && (*at)[0] + hw <= 1000.0 && (*at)[1] + hh <= 1000.0 && masked < 0.05)) return detector::View::hidden;
    detector::FindStats stats;
    const auto shape = detector::locate_shape(frame, window, box ? 0.0 : kItemRadius, box ? 0.45 : 0.25, &stats);
    if (shape && shape->pixels > 0) {
      if (std::hypot(shape->center.x - p.x, shape->center.y - p.y) < (box ? 0.25 : 0.08)) return detector::View::present;  // 검출기만 놓쳤다
      if (std::hypot(shape->center.x - camera.x, shape->center.y - camera.y) < distance - 0.10) return detector::View::unknown;  // 앞에 다른 것이 가렸다
    }
    // 덩어리가 없고 창 절반 넘게 depth 가 있다 → 그 자리에 바닥만 보인다 (값이 없으면 · 너무 가까우면 모른다)
    if (stats.window_pixels > 0 && stats.valid * 2 >= stats.window_pixels) return detector::View::empty;
    // 0.9 m 넘은 물품은 검출기가 자주 못 본다 — depth 로 모르면 놓침 시간을 세지 않는다 (2026-12-10 시뮬: 1 m 의 누운 종이 · 캔 마커가 지워졌다)
    return !box && distance > 0.9 ? detector::View::hidden : detector::View::unknown;
  }, stamp, options_.track);
  // seen 의 물체마다 붙은 트랙
  for (std::size_t i = 0; i < keep.size() && i < changes.ids.size(); ++i) {
    const auto m = std::find_if(marks_.begin(), marks_.end(), [&](const auto& k) { return k.id == changes.ids[i]; });
    if (m == marks_.end() || keep[i].object < 0 || keep[i].object >= static_cast<int>(objects.size())) continue;
    srf_engine::Json t = srf_engine::Json::object();
    t["id"] = static_cast<std::int64_t>(m->id);
    t["state"] = m->state;
    t["confidence"] = std::round(m->confidence * 100.0) / 100.0;
    objects[static_cast<std::size_t>(keep[i].object)]["track"] = std::move(t);
  }
  changes.removed.insert(changes.removed.end(), off.begin(), off.end());
  result.removed = std::move(changes.removed);
  auto& out = result.upsert;
  out.header = srf_engine::msgs::Header{now(), "map"};
  for (const auto k : changes.changed)
    if (marks_[k].state != "tentative") out.markers.push_back(detector::map_marker(marks_[k]));  // 후보는 지도에 안 올린다 (확정 · 유지 · 기억만)
  if (stamp - tracks_at_ >= 0.2 || !result.removed.empty()) tracks_at_ = stamp, result.tracks = detector::tracks_json(marks_).dump();
  return result;
}

srf_engine::Json ObjectDetectorNode::tracks() {
  std::lock_guard<std::mutex> guard(marks_mutex_);
  return detector::tracks_json(marks_);
}

}  // namespace rl_recycling

namespace rl_recycling {

}  // namespace rl_recycling
