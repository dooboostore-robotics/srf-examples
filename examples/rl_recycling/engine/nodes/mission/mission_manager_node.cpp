#include <set>
#include "mission_manager_node.hpp"
#include "nodes/model_config.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <thread>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/qos.hpp"

#include "srf_engine/math.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include <filesystem>
#include <fstream>
#include <sstream>

#include "srf_engine/util/base64.hpp"
#include "srf_engine/util/env.hpp"
#include "srf_engine/util/http.hpp"
#include "srf_engine/util/json.hpp"


namespace rl_recycling {

std::optional<std::string> parse_command(const std::string& text) {
  std::string t = text;
  std::transform(t.begin(), t.end(), t.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  const auto has = [&](const char* word) { return t.find(word) != std::string::npos; };
  // "중지하고 처음위치로" · "처음위치로" · "원위치" · "복귀" → 하던 것을 멈추고 출발 자리로
  if ((has("처음") && (has("위치") || has("자리"))) || has("원위치") || has("복귀") || has("home")) return "home";
  // 종류는 나누지 않는다: 보이는 것을 다 집어 종류대로 회수통에 넣는다
  if (has("트래킹") || has("tracking")) return "track";  // 단계 버튼: 매니퓰레이터 오브젝트 tracking
  if (has("기억") || has("remember")) return "remember";  // 지금 자리를 "here" 로 기억
  if (has("분리수거") || has("recycle")) return "recycle";
  return std::nullopt;
}

namespace {
// goal 글 → 스킬 이름: JSON {"skill": 이름, …인자} (args 에 담는다) 또는 명령 문장 (parse_command). 모르면 ""
std::string skill_of(const std::string& text, srf_engine::Json& args) {
  if (const auto json = text.rfind('{', 0) == 0 ? srf_engine::Json::parse(text) : std::nullopt; json && json->is_object()) {
    args = *json;
    return args["skill"].as_string();
  }
  return parse_command(text).value_or("");
}
}  // namespace

std::vector<srf_engine::msgs::Pose2D> search_route(const srf_engine::msgs::MapMarkers& markers) {
  std::vector<std::pair<int, srf_engine::msgs::Pose2D>> found;
  for (const auto& m : markers.markers) {
    if (m.kind != "search" || m.name.rfind("search_", 0) != 0) continue;
    try {
      found.push_back({std::stoi(m.name.substr(7)), {m.pose.position.x, m.pose.position.y, srf_engine::math::yaw_of(m.pose.orientation)}});
    } catch (const std::exception&) {  // search_ 뒤가 번호가 아니다
    }
  }
  std::sort(found.begin(), found.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
  std::vector<srf_engine::msgs::Pose2D> route;
  for (const auto& [n, pose] : found) route.push_back(pose);
  return route;
}

namespace {

constexpr double kPi = 3.14159265358979323846;
// 판단 문턱 · 시간 · 속도 · 거리 · 기능 켜고 끄기는 정책 파일 (pol_, artifacts/rl_recycling/configs/policy/mission/) — 여기는 로봇 사양만
// 손목 카메라 화면 세로 가운데에 r (base_link) 앞 바닥 물체가 오는 고개 (joint4, 보는 자세 joint2·3) — 시뮬 눈 검출 1,800 장의 가운데값 (2026-12-07)
double head_tilt_for(double r, const Table& k) {  // k = 정책 head.tilt_table [[거리, joint4], …] (거리 오름차순)
  if (k.empty()) return 0.9;
  if (r <= k.front()[0]) return k.front()[1];
  for (std::size_t i = 1; i < k.size(); ++i)
    if (r <= k[i][0]) return k[i - 1][1] + (k[i][1] - k[i - 1][1]) * (r - k[i - 1][0]) / (k[i][0] - k[i - 1][0]);
  return k.back()[1];
}
// joint1 = 0 이 보는 쪽 (base_link yaw) — URDF joint1 origin rpy yaw. 0 = 앞 (뒤 ±18° 는 못 간다). 2026-12-10 사용자: 뒤 영점에서 되돌림
constexpr double kJoint1Zero = 0.0;
// base_link 에서 본 방향 yaw → 그쪽을 보는 joint1 값
double joint1_of(double yaw) { return std::atan2(std::sin(yaw - kJoint1Zero), std::cos(yaw - kJoint1Zero)); }

template <class M>  // MapMarker · MapZone
std::string prop(const M& m, const std::string& key) {
  for (const auto& kv : m.properties) {
    if (kv.key == key) return kv.value;
  }
  return {};
}

}  // namespace

bool grasp_reaches(double x, double y, double z, double pre, double prefer_deg, double footprint_z) {
  for (double d = std::max(-60.0, prefer_deg - 40.0); d <= 90.0; d += 5.0)
    if (arm_reaches({x, y, z}, d * kPi / 180.0, footprint_z) && arm_reaches({x, y, z + pre}, d * kPi / 180.0, footprint_z)) return true;
  return false;
}

std::array<srf_engine::msgs::Point, 2> arm_camera_tcp(const std::array<double, 4>& q, const srf_engine::msgs::Point& cam, double footprint_z) {
  // URDF (turtlebot3_manipulation.urdf): joint2 는 base_link (-0.080, 0, 0.1775 + footprint_z), 위팔 (0.024, 0.128) · 아래팔 0.124 · 손끝 link5 에서 0.126
  const auto ry = [](double x, double z, double t) { return std::array<double, 2>{x * std::cos(t) + z * std::sin(t), -x * std::sin(t) + z * std::cos(t)}; };
  const auto e = ry(0.024, 0.128, q[1]), f = ry(0.124, 0.0, q[1] + q[2]);
  const double p = q[1] + q[2] + q[3], r5 = e[0] + f[0], z5 = 0.1775 + footprint_z + e[1] + f[1];
  const auto place = [&](const srf_engine::msgs::Point& v) {  // link5 에서 본 v → base_link
    const auto a = ry(v.x, v.z, p);
    const double r = r5 + a[0];
    const double yaw = q[0] + kJoint1Zero;
    return srf_engine::msgs::Point{-kArmYawX + r * std::cos(yaw) - v.y * std::sin(yaw), r * std::sin(yaw) + v.y * std::cos(yaw), z5 + a[1]};
  };
  return {place(cam), place(srf_engine::msgs::Point{0.126, 0.0, 0.0})};
}

std::optional<std::array<double, 4>> aim_joints(const srf_engine::msgs::Point& at, const srf_engine::msgs::Point& cam, double footprint_z, double standoff, double pitch_deg, double j1_min,
                                               double j1_max, bool camera_first) {
  // 그리퍼 축 (손목 → 손끝) 이 at 을 지나게 (자석처럼 그리퍼가 물체를 바라본다), 손끝은 at 에서 standoff 쯤 (더 가깝지는 않게),
  //   손목은 pitch_deg 쪽으로 내려다보고, at 이 카메라 화면 안 (광축에서 0.35 rad 안 — 세로 반화각 ~0.37) 에 든다.
  //   (카메라 → + 선을 맞추던 앞 판은 카메라가 그리퍼 위 6 cm · 옆 3 cm 라 먼 물체에 손목을 -23° 로 들고 joint1 을 옆으로 틀었다 — 실기 2026-12-09)
  const double down = 0.5235987756;  // 카메라는 그리퍼보다 30° 숙여 달렸다 (URDF camera_joint)
  const srf_engine::msgs::Point ahead{cam.x + std::cos(down), cam.y, cam.z - std::sin(down)};
  const auto dir = [](const srf_engine::msgs::Point& a, const srf_engine::msgs::Point& b) {
    const double x = b.x - a.x, y = b.y - a.y, z = b.z - a.z, l = std::sqrt(x * x + y * y + z * z);
    return std::array<double, 4>{x / l, y / l, z / l, l};
  };
  // 멀면 (그리퍼 축 위에 두면 카메라가 30° 숙여 있어 화면 위로 나간다) 카메라 광축을 물체에 — camera_mode
  bool camera_mode = false;
  const auto score = [&](const std::array<double, 4>& q, double& angle) {
    const auto [c, t] = arm_camera_tcp(q, cam, footprint_z);
    const auto w = arm_camera_tcp(q, srf_engine::msgs::Point{0.0, 0.0, 0.0}, footprint_z)[0];  // 손목 (link5)
    const auto look = arm_camera_tcp(q, ahead, footprint_z)[0];
    const auto g = dir(w, t), o = dir(t, at), v = dir(c, look), s = dir(c, at);
    const double seen = std::acos(std::clamp(v[0] * s[0] + v[1] * s[1] + v[2] * s[2], -1.0, 1.0));
    angle = camera_mode ? seen : std::acos(std::clamp(g[0] * o[0] + g[1] * o[1] + g[2] * o[2], -1.0, 1.0));
    if (o[3] < 0.8 * standoff || seen > 0.35 || t.z < footprint_z + 0.03 || c.z < footprint_z + 0.05) return 1e9;
    return 10.0 * angle + std::abs(q[1] + q[2] + q[3] - pitch_deg * kPi / 180.0) + 0.5 * (o[3] - standoff);
  };
  // 그리퍼 축은 joint1 을 지나는 팔 평면에 있다 — joint1 은 물체 쪽 (카메라는 옆 3 cm 라 camera_mode 에서는 조금 더 튼다)
  const double yaw = joint1_of(std::atan2(at.y, at.x + kArmYawX));
  std::array<double, 4> best{};
  double best_cost = 1e9, angle = 0.0;
  for (const bool mode : {camera_first, !camera_first}) {
    camera_mode = mode;
    for (double j1 = std::max(j1_min, yaw - (mode ? 0.1 : 0.0)); j1 <= std::min(j1_max, yaw + (mode ? 0.1 : 0.0)) + 1e-9; j1 += 0.01)
      for (double j2 = -1.0; j2 <= 1.0 + 1e-9; j2 += 0.05)
        for (double j3 = -0.9; j3 <= 0.3 + 1e-9; j3 += 0.05)
          for (double j4 = -1.7; j4 <= 2.0 + 1e-9; j4 += 0.02) {
            const std::array<double, 4> q{j1, j2, j3, j4};
            const double cost = score(q, angle);
            if (angle < 0.05 && cost < best_cost) best = q, best_cost = cost;
          }
    if (best_cost < 1e9) break;
  }
  if (best_cost >= 1e9) return std::nullopt;
  const auto coarse = best;
  for (double d4 = -0.02; d4 <= 0.02 + 1e-9; d4 += 0.001) {
    const std::array<double, 4> q{coarse[0], coarse[1], coarse[2], coarse[3] + d4};
    const double cost = score(q, angle);
    if (cost < best_cost) best = q, best_cost = cost;
  }
  (void)score(best, angle);
  if (angle > 0.02) return std::nullopt;  // 1° 넘게 빗나간다
  return best;
}

std::optional<srf_engine::msgs::Point> front_point(const srf_engine::msgs::LaserScan& scan, const srf_engine::msgs::Transform& base_from_scan, double half_width) {
  std::optional<srf_engine::msgs::Point> best;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r <= scan.range_min) continue;
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const auto p = srf_engine::math::apply(base_from_scan, srf_engine::msgs::Point{r * std::cos(angle), r * std::sin(angle), 0.0});
    if (p.x <= 0.07 || std::abs(p.y) >= half_width) continue;  // 차체 앞 끝 (0.069) 뒤 — 몸 옆·위 점이다 (몸 앞 끝은 카메라 0.086 이지만, 거기까지 붙은 것도 봐야 한다)
    if (!best || p.x < best->x) best = p;
  }
  return best;
}

std::vector<SeenObject> parse_seen(const srf_engine::Json& seen, bool with_boxes) {
  std::vector<SeenObject> out;
  if (!seen["objects"].is_array()) return out;
  for (const auto& o : seen["objects"].as_array()) {
    const auto& base = o["base"];
    const auto& box = o["bbox"];
    const bool has_base = base.is_array() && base.as_array().size() >= 3;
    if (!has_base && !with_boxes) continue;
    SeenObject s;
    s.category = o["category"].as_string();
    s.has_base = has_base;
    if (o["track"].is_object()) s.track_id = o["track"]["id"].as_int(-1);
    if (has_base) s.base = {base.as_array()[0].as_double(), base.as_array()[1].as_double(), base.as_array()[2].as_double()};
    if (const auto& bb = o["base_bbox"]; bb.is_array() && bb.as_array().size() >= 3) s.base_bbox = srf_engine::msgs::Point{bb.as_array()[0].as_double(), bb.as_array()[1].as_double(), bb.as_array()[2].as_double()};
    if (o["axis_yaw"].is_number()) s.axis_yaw = o["axis_yaw"].as_double() * kPi / 180.0, s.elongation = o["elongation"].as_double();
    if (o["angle"].is_number()) s.image_angle = o["angle"].as_double(), s.image_angle_confidence = o["angle_confidence"].as_double(1.0);
    if (box.is_array() && box.as_array().size() >= 4) {
      s.cx = 0.5 * (box.as_array()[0].as_double() + box.as_array()[2].as_double());
      s.cy = 0.5 * (box.as_array()[1].as_double() + box.as_array()[3].as_double());
    } else if (with_boxes) {
      continue;
    }
    out.push_back(s);
  }
  return out;
}

const srf_engine::msgs::MapMarker* pick_target(const srf_engine::msgs::MapMarkers& markers, const std::set<std::string>& wanted,
                                        const std::map<std::string, int>& skipped, double x, double y, double range) {
  const srf_engine::msgs::MapMarker* best = nullptr;
  double best_d = range;
  for (const auto& m : markers.markers) {
    if (m.owner != "object_detector" || !wanted.count(prop(m, "category"))) continue;
    int seen = 0;
    try {
      seen = std::stoi(prop(m, "seen"));
    } catch (const std::exception&) {
    }
    if (const auto s = skipped.find(m.name); s != skipped.end() && seen < s->second + 5) continue;  // 넘긴 것은 5번 더 보이면 다시 (그새 자리가 바뀌었을 수 있다)
    // 한 번 본 마커도 고른다 (사용자 2026-12-08: 검출하고도 lock on 을 안 한다 — 실기 검출은 깜빡여 본1 에 머문 마커를 194번 "고른 것 없음" 으로 지나쳤다)
    //   헛것이면 lock on 에서 서서 봐도 안 보여 마커가 지워진다
    const double d = std::hypot(m.pose.position.x - x, m.pose.position.y - y);
    if (d < best_d) best = &m, best_d = d;
  }
  return best;
}

const srf_engine::msgs::MapMarker* object_at(const srf_engine::msgs::MapMarkers& markers, double x, double y, double margin) {
  const srf_engine::msgs::MapMarker* best = nullptr;
  double best_d = 0.0;
  for (const auto& m : markers.markers) {
    if (m.owner != "object_detector" || prop(m, "category") == "bin") continue;
    double radius = 0.10;
    try {
      radius = std::stod(prop(m, "radius"));
    } catch (const std::exception&) {
    }
    const double d = std::hypot(m.pose.position.x - x, m.pose.position.y - y);
    if (d < radius + margin && (!best || d < best_d)) best = &m, best_d = d;
  }
  return best;
}

MissionManagerNode::MissionManagerNode(srf_engine::Context& context, std::vector<srf_engine::msgs::Point> footprint, std::string aim_offset, double camera_hfov_deg)
    : Node(context, "mission_manager"), footprint_(std::move(footprint)), camera_hfov_deg_(camera_hfov_deg), aim_offset_file_(std::move(aim_offset)) {
  register_recycle_action_codec();
  publish_status("idle", "", "");
  tf_listener_ = std::make_unique<srf_tf::TransformListener>(tf_buffer_, *this);
  through_ = std::make_unique<ThroughClient>(context, srf_nav::NAVIGATE_THROUGH_POSES_ACTION);
  move_ = std::make_unique<MoveClient>(context, srf_manipulation::MOVE_ACTION);
  vla_ = std::make_unique<VlaClient>(context, "vla_pick");
  map_subscription_ = subscribe<srf_engine::msgs::OccupancyGrid>("map", [this](const srf_engine::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    map_ = m;
  }, srf_engine::QOS_LATCHED);
  scan_subscription_ = subscribe<srf_engine::msgs::LaserScan>("scan", [this](const srf_engine::msgs::LaserScan& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    scan_ = m;
  }, srf_engine::QOS_SENSOR_DATA);
  // 손목 RealSense 컬러: 트래킹이 화면 비율을 본다 (물체를 재는 것은 PC object-detector)
  color_subscription_ = subscribe<srf_engine::msgs::Image>("camera/color/image_raw", [this](const srf_engine::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    color_ = m;
  });
  joint_subscription_ = subscribe<srf_engine::msgs::JointState>("joint_states", [this](const srf_engine::msgs::JointState& m) {
    static const std::array<const char*, 5> names{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
    std::array<double, 5> q{};
    double current = std::numeric_limits<double>::quiet_NaN();
    for (std::size_t k = 0; k < names.size(); ++k) {
      const auto at = std::find(m.name.begin(), m.name.end(), names[k]);
      const auto i = static_cast<std::size_t>(at - m.name.begin());
      if (at == m.name.end() || i >= m.position.size()) return;
      q[k] = m.position[i];
      if (k == 4 && i < m.effort.size()) current = m.effort[i];  // 그리퍼 모터 전류 (A) — 물체를 누르고 있으면 높다 (v1)
    }
    std::lock_guard<std::mutex> lock(mutex_);
    joints_ = q;
    joints_at_ = std::chrono::steady_clock::now();
    grip_current_ = current;
  });
  costmap_subscription_ = subscribe<srf_engine::msgs::OccupancyGrid>("local_costmap/costmap", [this](const srf_engine::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    local_costmap_ = m;
  }, srf_engine::QOS_LATCHED);
  markers_subscription_ = subscribe<srf_engine::msgs::MapMarkers>("map_markers", [this](const srf_engine::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    markers_ = m;
  }, srf_engine::QOS_LATCHED);
  tracks_subscription_ = subscribe<srf_engine::msgs::String>("object_detector/tracks", [this](const srf_engine::msgs::String& m) {
    auto json = srf_engine::Json::parse(m.data);
    if (!json || !json->is_array()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    tracks_ = std::move(*json);
  }, srf_engine::QOS_LATCHED);
  shapes_subscription_ = subscribe<srf_engine::msgs::String>("object_detector/shapes", [this](const srf_engine::msgs::String& msg) {
    auto json = srf_engine::Json::parse(msg.data);
    if (!json) return;
    std::lock_guard<std::mutex> lock(mutex_);
    shapes_report_ = std::move(*json);
    ++shapes_seq_;
  });
  held_subscription_ = subscribe<srf_engine::msgs::String>("object_detector/held", [this](const srf_engine::msgs::String& m) {
    const auto json = srf_engine::Json::parse(m.data);
    if (!json) return;
    std::lock_guard<std::mutex> lock(mutex_);
    held_points_ = static_cast<int>((*json)["points"].as_int(-1));
    held_at_ = now();
  });
  seen_subscription_ = subscribe<srf_engine::msgs::String>("object_detector/seen", [this](const srf_engine::msgs::String& m) {
    const auto json = srf_engine::Json::parse(m.data);
    if (!json || (*json)["camera"].as_string() != "realsense") return;  // 깊이 (3D) 는 RealSense 영상만
    auto objects = parse_seen(*json);
    auto view = parse_seen(*json, true);
    std::optional<std::array<double, 2>> gripper;
    if (const auto& g = (*json)["gripper"]; g.is_array() && g.as_array().size() >= 2) gripper = std::array<double, 2>{g.as_array()[0].as_double(), g.as_array()[1].as_double()};
    std::lock_guard<std::mutex> lock(mutex_);
    seen_ = std::move(objects);
    seen_view_ = std::move(view);
    seen_gripper_ = gripper;
    seen_stamp_ = (*json)["stamp"].as_double();
    ++seen_seq_;
  });
  {
    std::string why;
    poses_ = load_arm_poses(configs_dir(this->context()), why);
    actions_ = load_arm_actions(configs_dir(this->context()), why);
    if (!why.empty()) logger().warn("MissionManager: [자세] %s", why.c_str());
  }
  server_ = std::make_unique<Server>(
      context, "recycle", [this](Handle& handle) { return run(handle); },
      [this](const srf_engine::msgs::String& goal) {
        // 같은 자원 (팔 · 바퀴 · 그리퍼) 을 쓰는 스킬이 돌면 거부 — 이유는 skills/status 의 rejected.
        //   "처음위치로" 는 하던 것을 멈추게 하고 받는다 (run 이 generation 을 올린다). 모르는 명령은 run 이 실패로 알린다
        srf_engine::Json args;
        const std::string name = skill_of(goal.data, args);
        if (!find_skill(name) || name == "home") return true;
        const auto why = skills_.check(name);
        if (why.empty()) return true;
        logger().warn("MissionManager: [스킬] %s 거부: %s", find_skill(name)->title.c_str(), why.c_str());
        skills_.reject(name, why, now());
        publish_skills();
        return false;
      },
      5);  // 감지 · 주행 트래킹 (카메라만) 은 팔 · 바퀴 스킬과 같이 돈다 + 켜질 때 수납
  // 정책 파일 목록 (viz 분리수거 탭의 선택 상자): {"default": 시작 정책, "policies": [{name, vla, url, fallback, warnings}]}
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>("recycle/policies", [this](const srf_engine::msgs::String&) {
    const std::string dir = policy_dir(this->context()).string();
    std::vector<std::string> names;
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec))
      if (entry.path().extension() == ".yaml" && entry.path().stem() != "schema") names.push_back(entry.path().stem().string());
    std::sort(names.begin(), names.end());
    srf_engine::Json out = srf_engine::Json::object();
    out["default"] = srf_engine::env::get("SRF_MISSION_POLICY", "default");
    auto list = srf_engine::Json::array();
    for (const auto& name : names) {
      srf_engine::Json p = srf_engine::Json::object();
      p["name"] = name;
      try {
        const auto loaded = load_mission_policy(dir, name);
        p["vla"] = loaded.policy.pick.vla.enabled;
        p["url"] = srf_engine::http::shown_url(loaded.policy.pick.vla.url);
        p["fallback"] = loaded.policy.pick.vla.fallback;
        p["warnings"] = static_cast<std::int64_t>(loaded.warnings.size());
      } catch (const std::exception& e) {
        p["error"] = std::string(e.what());
      }
      list.push(p);
    }
    out["policies"] = list;
    return srf_engine::msgs::String{out.dump()};
  }, srf_engine::ServiceIntrospection::Metadata);  // 서버 주소에 열쇠가 들었을 수 있다
  const auto stop_all = [this] {  // 스킬 전부 (모두 중지)
    ++generation_;
    drive_track_stop_ = true;
    grip_check_stop_ = true;
  };
  create_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>("recycle/stop", [this, stop_all](const srf_engine::msgs::TriggerRequest&) {
    if (active_.load() == 0 && !skills_.running("drive_track") && !skills_.running("grip_check")) return srf_engine::msgs::TriggerResponse{false, "하던 미션이 없다"};
    stop_all();
    return srf_engine::msgs::TriggerResponse{true, "중지"};
  });
  // 멈춤 (MoveIt 의 정지 토픽: 팔 멈추기 · E-STOP): 팔 goal 만 취소되면 미션이 다음 goal 을 보내 또 움직이고 바퀴는 계속 갔다 — 미션도 끝낸다. 이어서 하려면 사람이 다시 시작한다
  subscribe<srf_engine::msgs::String>("trajectory_execution_event", [this, stop_all](const srf_engine::msgs::String& event) {
    if (event.data != "stop") return;
    if (active_.load() != 0 || skills_.running("drive_track") || skills_.running("grip_check"))  // E-STOP 이 걸린 동안에는 0.5 s 마다 온다
      logger().warn("MissionManager: stop arm or E-STOP: ends everything it was doing");
    stop_all();
  }, srf_engine::QOS_DEFAULT);
  // 스킬 하나 중지: {"skill": 이름} (또는 이름만)
  create_service<srf_engine::msgs::String, srf_engine::msgs::String>("skills/stop", [this](const srf_engine::msgs::String& request) {
    const auto json = srf_engine::Json::parse(request.data);
    const std::string name = json && json->is_object() ? (*json)["skill"].as_string() : request.data;
    srf_engine::Json out = srf_engine::Json::object();
    const Skill* skill = find_skill(name);
    out["ok"] = skill && skills_.running(name);
    if (!skill) {
      out["message"] = "모르는 스킬: " + name;
    } else if (!out["ok"].as_bool()) {
      out["message"] = skill->title + ": 사용중이 아니다";
    } else {
      // shortcut: 팔 · 바퀴 스킬은 모두 팔을 써서 한 번에 하나뿐 — generation 하나로 멈춘다. 자원이 안 겹치는 구동 스킬이 같이 돌게 되면 스킬마다 generation 으로
      if (name == "drive_track") drive_track_stop_ = true;
      else if (name == "grip_check") grip_check_stop_ = true;
      else ++generation_;
      out["message"] = "중지: " + skill->title;
    }
    return srf_engine::msgs::String{out.dump()};
  });
  skills_timer_ = create_timer(1.0, [this] { publish_skills(); });
  // 켜질 때 · OpenCR 가 다시 켜질 때 (joint_states 가 5 s 넘게 끊겼다 다시 온다) 팔을 수납 — 자세 스킬 stow, 실패하면 3 s 뒤 다시 (5번)
  boot_ = std::thread([this] {
    bool need = true;
    while (!closing_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      std::chrono::steady_clock::time_point at;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        at = joints_at_;
      }
      if (at == std::chrono::steady_clock::time_point{}) continue;  // 관절 값이 아직 안 왔다
      const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - at).count();
      // 5 s: 시뮬 10배속 · 무거울 때 2~3 s 끊김이 있었다 (OpenCR 다시 켜짐은 그보다 길다). shortcut: 끊긴 시간만 본다 — OpenCR 이 켜짐을 알리면 그것으로
      if (age > 5.0) {
        if (!need) logger().warn("MissionManager: [자세] joint_states 가 %.0f s 끊겼다 (OpenCR 꺼짐?) — 다시 오면 수납한다", age);
        need = true;
        continue;
      }
      if (!need) continue;
      need = false;
      if (!skills_.holder("팔").empty()) continue;  // 다른 스킬이 팔을 쓰는 중 — 그 스킬에 맡긴다
      for (int k = 1; k <= 5 && !closing_; ++k) {
        const int before = generation_;
        Handle handle("boot_stow", srf_engine::msgs::String{R"({"skill":"pose","name":"stow"})"}, {});
        const auto r = srf_engine::Json::parse(run(handle).data).value_or(srf_engine::Json::object());
        if (r["ok"].as_bool()) {
          logger().info("MissionManager: 켜짐 → 팔 수납 (%d번째)", k);
          break;
        }
        logger().warn("MissionManager: 켜짐 → 팔 수납 실패 (%d/5): %s", k, r["error"].as_string().c_str());
        if (r["state"].as_string() == "rejected") break;  // 다른 스킬이 팔을 쓴다 — 그 스킬에 맡긴다
        for (int w = 0; w < 30 && !closing_; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (generation_ != before + 1) break;  // 그 사이 멈추라 했거나 (팔 멈추기 · E-STOP · 중지) 다른 스킬이 시작했다 — 다시 접지 않는다
      }
    }
  });
  logger().info("MissionManager: ready (action=recycle, service=recycle/stop, topic=recycle/status)");
}

MissionManagerNode::~MissionManagerNode() {
  closing_ = true;
  ++generation_;  // 수납 중이면 멈춘다
  server_->shutdown();  // 도는 스킬이 끝날 때까지 — server_ 는 맨 앞 멤버라 저절로는 맨 나중에 멈춘다 (그동안 스킬이 지워진 멤버를 만진다)
  if (boot_.joinable()) boot_.join();
  shutdown();
}

bool MissionManagerNode::arm_pose(Handle& handle, int generation, const std::array<double, 4>& q, const std::string& preset, std::string& error) {
  srf_manipulation::MoveGroupGoal goal;
  if (preset.empty()) {
    goal.joint_goal = {q[0], q[1], q[2], q[3]};
  } else {  // 자세 이름 (poses_) — 그리퍼도 그 자세대로 (open · close, 없으면 그대로)
    const ArmPose* p = find_pose(poses_, preset);
    if (!p) return error = pose_missing(poses_, preset), false;
    goal.joint_goal = {p->joints[0], p->joints[1], p->joints[2], p->joints[3]};
    if (p->grip == "open") goal.grip = pol_.pick.grip_open;
    else if (p->grip == "close") goal.grip = pol_.pick.grip_closed;
    // 들고 가는 중에는 같은 자세에 그리퍼만 닫힘 — 쥔 것을 떨구지 않게 (들고 가는 자세는 주행 자세로 합쳤다, 사용자 2026-12-15)
    if (carrying_) goal.grip = pol_.pick.grip_closed;
  }
  goal.speed = pol_.pick.arm_fast;
  goal.cartesian = false;
  // 수납 · 주행 자세도 바로 간다 — 중간에 팔을 하늘로 뻗던 단계는 뺐다 (사용자 2026-12-11: 그리퍼 조립을 바로잡아 걸림이 없어졌다)
  return arm(handle, generation, goal, error);
}

srf_engine::msgs::String MissionManagerNode::run(Handle& handle) {
  const std::string text = handle.goal().data;
  srf_engine::Json args;
  const std::string name = skill_of(text, args);
  const Skill* skill = find_skill(name);
  srf_engine::Json result = srf_engine::Json::object();
  result["command"] = name;
  result["ok"] = false;
  if (!skill) {
    result["state"] = "failed";
    result["error"] = "모르는 명령: \"" + text + "\" (분리수거해 · 트래킹 · 감지 · 중지하고 처음위치로 · {\"skill\": 이름}, 중지는 recycle/stop)";
    if (skills_.holder("팔").empty()) publish_status("failed", "", result["error"].as_string());
    return srf_engine::msgs::String{result.dump()};
  }
  if (name == "grip_check") return grip_check(handle);  // 감지처럼 generation 밖 — 다른 스킬과 같이 돈다
  if (name == "drive_track") return drive_track(handle, args);  // 감지처럼 generation 밖 — run_skill 은 시작마다 generation 을 올려 같이 도는 goto 가 이것을 멈췄을 것이다
  if (name == "remember") return remember(args);  // 팔 · 바퀴를 안 쓴다 — run_skill (generation 을 올려 도는 스킬을 멈춘다) 을 거치지 않는다
  if (name == "home") {  // 처음 위치로: 하던 것을 멈추게 하고 (팔 · 바퀴가 풀릴 때까지 10 s) 받는다
    ++generation_;
    for (int k = 0; k < 100 && !skills_.check(name).empty(); ++k) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (const auto why = skills_.start(name, now()); !why.empty()) {
    logger().warn("MissionManager: [스킬] %s 거부: %s", skill->title.c_str(), why.c_str());
    skills_.reject(name, why, now());
    publish_skills();
    result["state"] = "rejected";
    result["error"] = "거부: " + why;
    return srf_engine::msgs::String{result.dump()};
  }
  logger().info("MissionManager: [스킬] %s 시작", skill->title.c_str());
  publish_skills();
  srf_engine::msgs::String out;
  try {
    out = run_skill(handle, name, text, args);
  } catch (const std::exception& e) {  // 자세 없음 · 그 밖 — 상태판이 사용중으로 남지 않게
    set_phase("");
    publish_status("failed", name, e.what());
    result["state"] = "failed";
    result["error"] = std::string(e.what());
    out = srf_engine::msgs::String{result.dump()};
  }
  result = srf_engine::Json::parse(out.data).value_or(result);
  const std::string state = result["state"].as_string();
  const std::string korean = state == "done" ? "완료" : state == "stopped" ? "중지" : "실패";
  const double took = skills_.finish(name, korean, result, now());
  const std::string why = result[state == "done" ? "detail" : "error"].as_string();
  logger().info("MissionManager: [스킬] %s 시작 → %s (%.1f s)%s%s", skill->title.c_str(), korean.c_str(), took, why.empty() ? "" : " — ", why.c_str());
  publish_skills();
  return out;
}


srf_engine::msgs::String MissionManagerNode::remember(const srf_engine::Json& args) {
  // 기억 스킬 (끝이 있는 것, 자원 없음): {"skill":"remember", "name", "x"?, "y"?, "yaw"?, "category"?} — x · y 가 없으면 지금 로봇 자리 (map)
  //   {"skill":"remember", "name", "forget": true} 는 지운다. 결과 = 기억 목록 (object_detector 의 기억 마커)
  srf_engine::Json result = srf_engine::Json::object();
  result["command"] = "remember";
  if (const auto why = skills_.start("remember", now()); !why.empty()) {
    skills_.reject("remember", why, now());
    publish_skills();
    result["ok"] = false;
    result["state"] = "rejected";
    result["error"] = "거부: " + why;
    return srf_engine::msgs::String{result.dump()};
  }
  publish_skills();
  const std::string name = args["name"].as_string("here");
  const bool forget = args["forget"].as_bool(false);
  std::string error;
  srf_engine::Json request = srf_engine::Json::object();
  request["name"] = name;
  if (!forget) {
    request["category"] = args["category"].as_string("place");
    if (args["x"].is_number() && args["y"].is_number()) {
      request["x"] = args["x"].as_double(), request["y"] = args["y"].as_double(), request["yaw"] = args["yaw"].as_double(0.0);
    } else {
      try {
        const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
        request["x"] = t.translation.x, request["y"] = t.translation.y, request["yaw"] = srf_engine::math::yaw_of(t.rotation);
      } catch (const std::exception& e) {
        error = std::string("지금 자리 (map ← base_link) 를 모른다: ") + e.what();
      }
    }
  }
  if (error.empty()) {
    try {
      const auto reply = call_service<srf_engine::msgs::String, srf_engine::msgs::String>(forget ? "object_detector/forget" : "object_detector/remember", srf_engine::msgs::String{request.dump()});
      const auto json = srf_engine::Json::parse(reply.data).value_or(srf_engine::Json::object());
      result["memory"] = json["memory"];
      if (!json["ok"].as_bool(false)) error = json["error"].as_string("object_detector 가 거부했다");
    } catch (const std::exception& e) {
      error = std::string("object_detector 에 못 물었다: ") + e.what();
    }
  }
  result["name"] = name;
  result["ok"] = error.empty();
  result["state"] = error.empty() ? "done" : "failed";
  result[error.empty() ? "detail" : "error"] = error.empty() ? (forget ? "잊었다: " : "기억했다: ") + name : error;
  const double took = skills_.finish("remember", error.empty() ? "완료" : "실패", result, now());
  logger().info("MissionManager: [스킬] 기억 %s %s → %s (%.1f s)", forget ? "지우기" : "넣기", name.c_str(), error.empty() ? "완료" : error.c_str(), took);
  publish_skills();
  return srf_engine::msgs::String{result.dump()};
}

const std::array<double, 4>& MissionManagerNode::pose(const std::string& name) const {
  if (const ArmPose* p = find_pose(poses_, name)) return p->joints;
  throw std::runtime_error(pose_missing(poses_, name));
}

void MissionManagerNode::publish_skills() {
  auto out = skills_.json(now());
  auto list = srf_engine::Json::array();  // 팔 자세 (viz Manipulator 버튼 · 미션 패널 자세 스킬)
  {
    std::lock_guard<std::mutex> lock(poses_mutex_);
    for (const auto& p : poses_) {
      srf_engine::Json j = srf_engine::Json::object();
      j["name"] = p.name;
      j["title"] = p.title;
      list.push(j);
    }
  }
  out["poses"] = list;
  auto actions = srf_engine::Json::array();  // 팔 행동 (미션 패널 manipulator 행동 버튼)
  {
    std::lock_guard<std::mutex> lock(poses_mutex_);
    for (const auto& a : actions_) {
      srf_engine::Json j = srf_engine::Json::object();
      j["name"] = a.name;
      j["title"] = a.title;
      actions.push(j);
    }
  }
  out["actions"] = actions;
  publish<srf_engine::msgs::String>("skills/status", srf_engine::msgs::String{out.dump()}, srf_engine::QOS_LATCHED);
}

srf_engine::msgs::String MissionManagerNode::run_skill(Handle& handle, const std::string& command, const std::string& text, const srf_engine::Json& args) {
  srf_engine::Json result = srf_engine::Json::object();
  result["command"] = command;
  const auto finish = [&](const std::string& state, const std::string& detail) {
    set_phase("");
    if (command == "recycle") beep(state == "done" ? "mission_done" : "mission_fail");
    publish_status(state, command, detail);
    result["ok"] = state == "done";
    result["state"] = state;
    result[state == "done" ? "detail" : "error"] = detail;
    return srf_engine::msgs::String{result.dump()};
  };
  const int generation = ++generation_;  // 하던 run 은 이걸 보고 멈춘다
  ++active_;
  struct Leave {
    std::atomic<int>& n;
    ~Leave() { --n; }
  } leave{active_};
  logger().info("MissionManager: 명령 %s (\"%s\")", command.c_str(), text.c_str());
  {
    std::string why;  // 팔 자세: 명령마다 다시 읽는다
    auto poses = load_arm_poses(configs_dir(this->context()), why);
    auto actions = load_arm_actions(configs_dir(this->context()), why);
    if (!why.empty()) logger().warn("MissionManager: [자세] %s", why.c_str());
    std::lock_guard<std::mutex> lock(poses_mutex_);
    poses_ = std::move(poses);
    actions_ = std::move(actions);
  }
  if (command != "pose") (void)pose("cruise"), (void)pose("stow");  // 없으면 움직이기 전에 실패 ("자세 없음: …")
  {
    // 정책: 명령마다 다시 읽는다 — "분리수거해 policy=이름" 이 SRF_MISSION_POLICY (기본 default) 보다 앞. 못 읽으면 코드 기본값으로 계속
    //   "fallback=on|off" 는 그 정책의 pick.vla.fallback 을 덮어쓴다 (viz 분리수거 탭의 "VLA 실패 시")
    const auto arg = [&](const std::string& key) -> std::optional<std::string> {
      if (args.is_object() && args[key].is_string()) return args[key].as_string();  // {"skill":…, "policy":…}
      const auto at = text.find(key + "=");
      if (at == std::string::npos) return std::nullopt;
      const auto from = at + key.size() + 1, end = text.find(' ', from);
      return text.substr(from, end == std::string::npos ? std::string::npos : end - from);
    };
    const std::string name = arg("policy").value_or(srf_engine::env::get("SRF_MISSION_POLICY", "default"));
    const std::string dir = policy_dir(this->context()).string();
    try {
      auto loaded = load_mission_policy(dir, name);
      for (const auto& w : loaded.warnings) logger().warn("MissionManager: [정책] %s", w.c_str());
      std::string chain, changed;
      for (const auto& c : loaded.chain) chain += (chain.empty() ? "" : " → ") + c;
      for (const auto& c : loaded.changed) changed += (changed.empty() ? "" : " · ") + c;
      logger().info("MissionManager: [정책] %s (%s) 기본값과 다른 값: %s", loaded.policy.name.c_str(), chain.c_str(), changed.empty() ? "없음" : changed.c_str());
      pol_ = std::move(loaded.policy);
    } catch (const std::exception& e) {
      logger().warn("MissionManager: [정책] %s/%s.yaml 을 못 읽었다 (%s) — 코드 기본값으로", dir.c_str(), name.c_str(), e.what());
      pol_ = MissionPolicy{};
    }
    {  // 그리퍼 조준 offset — 다시 학습하지 않고 고치는 값 (없으면 0)
      const auto path = calibration_dir(this->context()) / aim_offset_file_;
      std::ifstream in(path);
      std::stringstream text_in;
      text_in << in.rdbuf();
      const auto json = in ? srf_engine::Json::parse(text_in.str()) : std::nullopt;
      aim_offset_px_ = {json ? (*json)["aim_dx_px"].as_double(0.0) : 0.0, json ? (*json)["aim_dy_px"].as_double(0.0) : 0.0};
      pet_standing_pull_m_ = json ? (*json)["pet_standing_pull_m"].as_double(0.0) : 0.0;
      if (!json) logger().warn("MissionManager: [offset] %s 을 못 읽었다 — 0 으로", path.string().c_str());
      else logger().info("MissionManager: [offset] 그리퍼 조준 (%.0f, %.0f) px · 선 페트 당김 %.3f m", aim_offset_px_[0], aim_offset_px_[1], pet_standing_pull_m_);
    }
    if (const auto fallback = arg("fallback"); fallback && (*fallback == "on" || *fallback == "off")) {
      pol_.pick.vla.fallback = *fallback == "on";
      logger().info("MissionManager: [정책] 명령이 pick.vla.fallback=%s 로 덮어씀", *fallback == "on" ? "true" : "false");
    }
    // 집기 방식 (viz VLA 패널, model.json planner.mode = script|vla|claude, 사용자 2026-12-11) — 정책 위에, 명령 (vla · planner) 아래
    if (const auto m = configured_value(configs_dir(this->context()), "planner", "mode"); m == "script" || m == "vla" || m == "claude") {
      pol_.pick.vla.enabled = m == "vla";
      pol_.pick.planner.mode = m == "claude" ? "claude" : "script";
      logger().info("MissionManager: [정책] model.json 집기 방식 %s → pick.vla.enabled=%s · pick.planner.mode=%s", m.c_str(), pol_.pick.vla.enabled ? "true" : "false",
                    pol_.pick.planner.mode.c_str());
    }
    // "vla": true|false (또는 vla=on|off) — 쥐는 것을 VLA 서버 (pick.vla.url) 에 맡길지. 줍기 스킬 · 분리수거 둘 다 (사용자 2026-12-11)
    const auto vla = args.is_object() && args["vla"].is_bool() ? std::optional<bool>(args["vla"].as_bool()) : std::optional<bool>();
    if (const auto v = vla ? vla : (arg("vla") == "on" ? std::optional<bool>(true) : arg("vla") == "off" ? std::optional<bool>(false) : std::nullopt)) {
      pol_.pick.vla.enabled = *v;
      logger().info("MissionManager: [정책] 명령이 pick.vla.enabled=%s 로 덮어씀", *v ? "true" : "false");
    }
    // "planner": "claude"|"script" (또는 planner=claude) — 스크립트 집기 전에 쥘 곳을 Claude 서버에 물을지 (사용자 2026-12-11)
    if (const auto planner = arg("planner"); planner && (*planner == "claude" || *planner == "script")) {
      pol_.pick.planner.mode = *planner;
      logger().info("MissionManager: [정책] 명령이 pick.planner.mode=%s 로 덮어씀", planner->c_str());
    }
    result["policy"] = pol_.name;
  }
  srf_engine::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  std::string error;
  const auto ended = [&](Drive d, const std::string& what) {
    return finish(d == Drive::Stopped ? "stopped" : "failed", what + (d == Drive::Stopped ? ": 중지" : ": " + error));
  };

  if (command == "pose") {
    const auto e = skill_pose(handle, generation, args["name"].as_string(), result);
    return finish(e.state, e.detail);
  }
  if (command == "action") {
    const auto e = skill_action(handle, generation, args["name"].as_string(), result);
    return finish(e.state, e.detail);
  }
  if (command == "home") {
    set_watch(false);
    const auto home = std::find_if(markers.markers.begin(), markers.markers.end(), [](const auto& m) {
      return m.name == "robot_home" ||
             std::any_of(m.properties.begin(), m.properties.end(), [](const auto& kv) { return kv.key == "role" && kv.value == "start"; });
    });
    if (home == markers.markers.end()) return finish("failed", "처음 위치 (robot_home) 마커가 없다");
    publish_status("running", command, "처음 위치로");
    const srf_engine::msgs::Pose2D goal{home->pose.position.x, home->pose.position.y, srf_engine::math::yaw_of(home->pose.orientation)};
    const auto d = drive(handle, generation, {goal}, false, error);
    if (d != Drive::Arrived) return ended(d, "처음 위치로");
    std::string ignore;
    (void)arm_pose(handle, generation, {}, "stow", ignore);  // 처음 자리에서는 접어 둔다
    return finish("done", "처음 위치에 왔다");
  }

  // 사용자 2026-12-09: 플랜을 처음부터 다시 짠다 — 단계 버튼으로 하나씩
  if (command == "track") {
    const auto e = skill_track(handle, generation, args["target"].is_number() ? std::to_string(args["target"].as_int()) : args["target"].as_string(), result);
    return finish(e.state, e.detail);
  }
  if (command == "place") {
    const auto e = skill_place(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "bin_approach") {
    const auto e = skill_bin_approach(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "bin_place") {
    const auto e = skill_bin_place(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "bin_close") {
    const auto e = skill_bin_close(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "goto") {
    const auto e = skill_goto(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "reorder_depth") {
    const auto e = skill_reorder_depth(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "pick_vla") {  // 3D lockon 마커 pick(VLA) — pick(depth) 와 같은 측정 · 끝 처리, 집기만 VLA (IK 가 안 나오면 그렇다고)
    srf_engine::Json a = args;
    a["by"] = "vla";
    const auto e = skill_pick_depth(handle, generation, a, result);
    return finish(e.state, e.detail);
  }
  if (command == "pick_depth") {
    const auto e = skill_pick_depth(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "approach_fine") {
    const auto e = skill_approach_fine(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "approach") {
    const auto e = skill_approach(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "look_around") {
    const auto e = skill_look_around(handle, generation, result);
    return finish(e.state, e.detail);
  }

  if (command == "recycle") {
    const auto e = skill_recycle(handle, generation, result);
    return finish(e.state, e.detail);
  }
  return finish("failed", "모르는 스킬: " + command);
}

MissionManagerNode::Drive MissionManagerNode::drive(Handle& handle, int generation, const std::vector<srf_engine::msgs::Pose2D>& goals, bool look,
                                      std::string& error, const srf_engine::msgs::Point* aim, std::optional<double> axis, std::optional<double> heading) {
  path_blocked_ = false, blocked_since_ = -1.0;
  refused_stands_.clear();
  pass_items_ = false;
  struct Waited {
    MissionManagerNode& self;
    ~Waited() { self.set_waiting(""), self.show_items({}); }
  } waited{*this};
  bool backed = false;
  for (int attempt = 0;; ++attempt) {
    const Drive d = drive_once(handle, generation, goals, look, error, aim, axis, heading);
    // 물건은 비키지 않으니 기다리지 않는다: 피해 갈 길이 없으면 이번에는 전처럼 지나간다
    if (d == Drive::Failed && error.find("경로 계획 실패") != std::string::npos && !known_items(aim).empty()) {
      logger().warn("MissionManager: [주행] 물건을 피해 갈 길이 없다 → 물건을 빼고 다시");
      pass_items_ = true;
      show_items({});
      for (int k = 0; k < 12 && alive(handle, generation); ++k) sim_sleep(0.1);  // global costmap 은 1 Hz
      error.clear();
      --attempt;
      continue;
    }
    // 상자가 길을 막아 길이 없다 (치우지 않는다): 비킬 때까지 서서 기다리며 다시 해 본다. 시간이 다 되면 부른 쪽이 이 목표를 뒤로 미룬다.
    //   몸이 지도 벽에 닿아 있으면 상자 탓이 아니다 — 아래의 벽에서 빠져나가기로
    if (d == Drive::Failed && !path_blocked_ && (error.find("경로 계획 실패") != std::string::npos || error.find("벽에 닿는다") != std::string::npos) &&
        !beside_wall() && box_blocks(error.find("벽에 닿는다") != std::string::npos)) {
      if (wait_blocked("상자가 길을 막아 돌아갈 길이 없다")) {
        // 길은 있는데 상자에 붙어 돌 자리가 없다 (controller 가 거부): 한 번은 물러나서 다시 — 같은 자리에서 되풀이하면 늘 같은 답이다
        if (error.find("벽에 닿는다") != std::string::npos) {
          if (last_stand_) refused_stands_.push_back(*last_stand_);  // 다음에는 다른 설 자리로 — 다른 쪽에는 넓은 길이 있을 수 있다
          if (!backed && !make_room(handle, generation, 0.20)) back_out(handle, generation, 0.20);
          backed = true;
        }
        for (int k = 0; k < 10 && alive(handle, generation); ++k) sim_sleep(0.1);
        if (!alive(handle, generation)) return Drive::Stopped;
        error.clear();
        --attempt;
        continue;
      }
      error = "길이 막혔다: 상자가 길을 막아 돌아갈 길이 없다";
    }
    if (d != Drive::Failed || attempt >= pol_.drive.stuck_retries || path_blocked_) try {  // 이동이 끝났다 — 진입점 · 원 표시도 지운다 (경로가 없어졌는데 남아 있었다, 사용자 2026-12-16)
        (void)call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("map_marker/remove", srf_engine::msgs::String{"goal_point,goal_circle"});
      } catch (const std::exception&) {
      }
    if (d == Drive::Arrived && last_stand_) settle(handle, generation, *last_stand_);  // nav2 는 20 cm 안에서 선다 — 설 자리까지 곧게 마저
    // 구석에서 앞이 막혀 (충돌 감시가 세움) 제자리였다: 뒤로 조금 빼서 돌 자리를 내고 길을 다시 낸다
    if (d != Drive::Failed || attempt >= pol_.drive.stuck_retries || path_blocked_) return d;
    // 길 계획 실패 ("시작이 벽 안" — 몸이 지도 벽 팽창 안, 미션이 받는 문구는 bt_navigator 의 "경로 계획 실패" 뿐이다): 아래 벽 반대쪽으로 빠져나가기로
    if (error.find("경로 계획 실패") != std::string::npos && error.find("벽에 닿는다") == std::string::npos) error += " (몸이 벽에 닿는다)";
    // 몸이 지도 벽에 붙어 컨트롤러가 첫 걸음부터 거부했다 ("…벽에 닿는다" — 칸막이 옆에서 집고 넣으러 갈 때, seed 42 2026-12-13):
    //   가장 가까운 지도 벽 (40 cm 안) 의 반대쪽으로 돌아 12 cm 나간 뒤 다시. back_out 은 몸 방향으로만 물러나 옆 벽에서는 못 벗어났다
    if (error.find("벽에 닿는다") != std::string::npos) {
      if (make_room(handle, generation, 0.20)) {  // 돌 자리부터: 붙은 채로는 벽 반대쪽으로도 못 돈다
        error.clear();
        continue;
      }
      std::optional<double> away;
      try {
        const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
        const double rx = tf.translation.x, ry = tf.translation.y, yaw = srf_engine::math::yaw_of(tf.rotation);
        std::lock_guard<std::mutex> lock(mutex_);
        double best = 0.40;
        for (double dx = -0.40; map_ && dx <= 0.40; dx += 0.02)
          for (double dy = -0.40; dy <= 0.40; dy += 0.02)
            if (const double r = std::hypot(dx, dy); r < best && !map_cells::on_floor(*map_, rx + dx, ry + dy)) best = r, away = std::remainder(std::atan2(-dy, -dx) - yaw, 2 * kPi);
        if (away) logger().warn("MissionManager: [주행] 몸이 벽에 붙었다 (%s, 벽까지 %.2f m) → 벽 반대쪽 (%.0f°) 으로 돌아 12 cm 나가 다시 (%d번째)", error.c_str(), best, *away * 180 / kPi, attempt + 1);
      } catch (const std::exception&) {
      }
      if (!away) return d;
      if (!turn(handle, generation, *away)) return alive(handle, generation) ? d : Drive::Stopped;
      for (int k = 0; alive(handle, generation) && k < 20; ++k) {
        if (const auto f = front(); f && f->x < pol_.drive.stop_x_m) break;
        base(0.06);
        sim_sleep(0.1);
      }
      base(0.0);
      error.clear();
      continue;
    }
    // 경로가 벽 끝을 스쳐 두 번 걸렸다: 벽에서 0.25 m 넘게 떨어진 우회점 (몸 둘레 0.25~0.45 m, 설 자리에 가장 가까운 곳) 을 먼저 거친다
    if (error.find("벽 모서리") != std::string::npos && last_stand_) {
      std::optional<srf_engine::msgs::Pose2D> via;
      try {
        const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
        const double gx = last_stand_->x, gy = last_stand_->y;
        std::lock_guard<std::mutex> lock(mutex_);
        const auto clear = [&](double x, double y, double r) {
          for (double dx = -r; dx <= r + 1e-9; dx += 0.04)
            for (double dy = -r; dy <= r + 1e-9; dy += 0.04)
              if (std::hypot(dx, dy) <= r && !map_cells::on_floor(*map_, x + dx, y + dy)) return false;
          return true;
        };
        double best = 1e9;
        for (double r = 0.25; map_ && r <= 0.451; r += 0.10)
          for (int k = 0; k < 24; ++k) {
            const double a = k * kPi / 12.0, x = t.x + r * std::cos(a), y = t.y + r * std::sin(a);
            if (const double g = std::hypot(gx - x, gy - y); g >= best || !clear(x, y, 0.25)) continue;
            bool line = true;  // 가는 곧은 길도 몸 반폭 (0.13 m) 만큼 비었나
            for (double s = 0.05; line && s < r; s += 0.05) line = clear(t.x + s * std::cos(a), t.y + s * std::sin(a), 0.13);
            if (line) best = std::hypot(gx - x, gy - y), via = srf_engine::msgs::Pose2D{x, y, std::atan2(gy - y, gx - x)};
          }
      } catch (const std::exception&) {
      }
      if (!via) return d;
      logger().warn("MissionManager: [주행] %s → 벽에서 먼 우회점 (%.2f, %.2f) 을 거쳐 다시 (%d번째)", error.c_str(), via->x, via->y, attempt + 1);
      CellPlan out;
      out.waypoints.push_back(*via);
      out.names.push_back("우회점");
      const auto leg = through_->send_goal(through_poses_goal(out, srf_engine::msgs::Header{now(), "map"}));
      while (leg->accepted() && leg->result(0.1).status == srf_engine::GoalStatus::Accepted)
        if (!alive(handle, generation)) {
          (void)leg->cancel();
          return Drive::Stopped;
        }
      error.clear();
      continue;
    }
    if (error.find("움직이지 못했다") == std::string::npos) return d;
    double rear = 10.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (scan_ && scan_->angle_increment != 0.0) {
        for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
          const double a = scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
          const double r = scan_->ranges[i];
          // 몸 폭 통로 (|y| < 0.15) 의 뒤만 — ±40° 부채꼴은 회수통 칸 옆벽을 뒤로 보고 바로 섰다 (seed 7: 칸 안에 남아 돌다 벽에 1048 번)
          const double x = r * std::cos(a), y = r * std::sin(a);
          if (x < 0.0 && std::abs(y) < pol_.drive.corridor_halfwidth_m && std::isfinite(r) && r > scan_->range_min) rear = std::min(rear, -x);  // 뒤 ±40°
        }
      }
    }
    // back_out 은 뒤 0.26 m 에서 스스로 선다 — 0.34 m 문턱은 벽 앞 7 cm 에 붙어 뒤 0.31 m 일 때 한 치도 안 물러나 탐색 13점을 다 날렸다 (seed 50 G)
    logger().warn("MissionManager: [주행] 갇혔다 (%s) → 뒤 %.2f m, 되는 만큼 (최대 12 cm) 물러나 다시 (%d번째)", error.c_str(), rear, attempt + 1);
    if (!make_room(handle, generation, pol_.drive.stuck_backoff_m)) back_out(handle, generation, pol_.drive.stuck_backoff_m);
    error.clear();
  }
}

void MissionManagerNode::set_waiting(const std::string& reason) {
  if (reason == waiting_reason_) return;
  waiting_reason_ = reason;
  logger().info("MissionManager: [기다림] %s", reason.empty() ? "끝" : reason.c_str());
  publish_status("running", "recycle", reason.empty() ? "다시 간다" : "기다린다: " + reason);
}

bool MissionManagerNode::wait_blocked(const std::string& reason) {
  try {
    const auto at = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
    if (blocked_since_ < 0.0 || std::hypot(at.x - blocked_at_.x, at.y - blocked_at_.y) > 0.30) blocked_since_ = now(), blocked_at_ = {at.x, at.y, 0.0};  // 그 뒤로 갔다: 다른 막힘
  } catch (const std::exception&) {
    if (blocked_since_ < 0.0) blocked_since_ = now();
  }
  set_waiting(reason);
  path_blocked_ = now() - blocked_since_ > pol_.drive.blocked_wait_s;
  return !path_blocked_;
}

bool MissionManagerNode::on_static(double x, double y) const {  // 지도의 벽 8 cm 안 (위치 추정 오차) 이거나 회수통 구역 10 cm 안
  constexpr double kWallMargin = 0.08;
  const double step = std::max(map_->info.resolution, 0.02);
  for (double dx = -kWallMargin; dx <= kWallMargin + 1e-9; dx += step)
    for (double dy = -kWallMargin; dy <= kWallMargin + 1e-9; dy += step)
      if (std::hypot(dx, dy) <= kWallMargin && !map_cells::on_floor(*map_, x + dx, y + dy)) return true;
  for (const auto& z : markers_.zones) {
    if (z.kind != "bin") continue;
    const double yaw = srf_engine::math::yaw_of(z.pose.orientation), dx = x - z.pose.position.x, dy = y - z.pose.position.y;
    if (std::abs(std::cos(yaw) * dx + std::sin(yaw) * dy) <= z.size.x / 2 + 0.10 && std::abs(-std::sin(yaw) * dx + std::cos(yaw) * dy) <= z.size.y / 2 + 0.10) return true;
  }
  return false;
}

bool MissionManagerNode::box_blocks(bool refused) {
  const auto seen = obstacles();
  if (!refused) return !seen.empty();  // 길 계획 실패: 어디의 상자든 길을 끊을 수 있다
  try {  // controller 가 거부했다: 몸 둘레에 상자가 없으면 상자 탓이 아니다
    const auto at = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
    return std::any_of(seen.begin(), seen.end(), [&](const auto& p) { return std::hypot(p.x - at.x, p.y - at.y) < 0.45; });
  } catch (const std::exception&) {
    return false;
  }
}

std::vector<srf_engine::msgs::Point> MissionManagerNode::obstacles() {
  std::vector<srf_engine::msgs::Point> out;
  try {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!map_ || !scan_) return out;
    const auto map_from_scan = tf_buffer_.lookup_transform("map", scan_->header.frame_id).transform;
    for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
      const double r = scan_->ranges[i], a = scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
      if (!std::isfinite(r) || r <= scan_->range_min) continue;
      const auto p = srf_engine::math::apply(map_from_scan, srf_engine::msgs::Point{r * std::cos(a), r * std::sin(a), 0.0});
      if (!on_static(p.x, p.y)) out.push_back({p.x, p.y, 0.0});
    }
  } catch (const std::exception&) {
  }
  return out;
}

std::vector<srf_engine::msgs::Point> MissionManagerNode::known_items(const srf_engine::msgs::Point* aim) {
  std::vector<srf_engine::msgs::Point> out;
  if (!pol_.drive.avoid_items || pass_items_) return out;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& m : markers_.markers) {
    const auto& p = m.pose.position;
    // 종류가 없는 형태는 바닥 · 벽 조각일 수 있고, 상자 (18 cm 넘게 높다) 는 라이다가 본다
    if (m.name.rfind("shape_", 0) != 0 || m.scale.z > 0.18 || (aim && std::hypot(p.x - aim->x, p.y - aim->y) < 0.12)) continue;
    if (const auto kind = prop(m, "class"); kind.empty() || kind == "obstacle") continue;
    const double yaw = srf_engine::math::yaw_of(m.pose.orientation), c = std::cos(yaw), s = std::sin(yaw);
    for (double u = -m.scale.x / 2; u <= m.scale.x / 2 + 1e-9; u += 0.025)
      for (double v = -m.scale.y / 2; v <= m.scale.y / 2 + 1e-9; v += 0.025) out.push_back({p.x + c * u - s * v, p.y + s * u + c * v, 0.1});
  }
  return out;
}

void MissionManagerNode::show_items(const std::vector<srf_engine::msgs::Point>& points) {
  if (!pol_.drive.avoid_items) return;
  std::vector<std::array<float, 3>> cloud;
  for (const auto& p : points) cloud.push_back({static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)});
  publish<srf_engine::msgs::PointCloud2>("known_items", srf_engine::make_cloud(cloud, {}, "map", now()), srf_engine::QOS_SENSOR_DATA);
}

bool MissionManagerNode::beside_wall() {
  try {
    const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    const double c = std::cos(srf_engine::math::yaw_of(tf.rotation)), s = std::sin(srf_engine::math::yaw_of(tf.rotation));
    const auto shape = body();
    std::lock_guard<std::mutex> lock(mutex_);
    constexpr double kCell = 0.05;  // costmap 한 칸
    for (double u = -0.35; map_ && u <= 0.35; u += 0.02)
      for (double v = -0.35; v <= 0.35; v += 0.02) {
        if (map_cells::on_floor(*map_, tf.translation.x + c * u - s * v, tf.translation.y + s * u + c * v)) continue;
        for (const double du : {-kCell, 0.0, kCell})
          for (const double dv : {-kCell, 0.0, kCell})
            if (inside_footprint(shape, u + du, v + dv)) return true;
      }
  } catch (const std::exception&) {
  }
  return false;
}

void MissionManagerNode::set_body(bool carrying) {
  namespace rcl = srf_engine::msgs::rcl_interfaces;
  carrying_ = carrying;
  const auto set = [this](const std::string& node, const std::vector<std::pair<std::string, srf_engine::ParamValue>>& values) {
    rcl::SetParametersRequest request;
    for (const auto& [name, value] : values) request.parameters.push_back({name, srf_engine::parameter_value_message(value)});
    try {
      const auto response = call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>(node + "/set_parameters_atomically", request);
      for (const auto& r : response.results)
        if (!r.successful) logger().warn("MissionManager: %s 의 몸 모양을 못 바꿨다: %s", node.c_str(), r.reason.c_str());
    } catch (const std::exception& e) {
      logger().warn("MissionManager: %s 의 몸 모양을 못 바꿨다: %s", node.c_str(), e.what());
    }
  };
  for (const char* costmap : {"global_costmap", "local_costmap"}) set(costmap, {{"footprint", footprint_string(body())}});
  set("collision_monitor", {{"PolygonStop.points", stop_polygon(body())}, {"PolygonSlow.points", slow_polygon(body())}});
}

std::optional<srf_engine::msgs::Pose2D> MissionManagerNode::stand_point(const srf_engine::msgs::Point& target, const std::string& label, std::optional<double> axis, std::optional<double> heading) {
  // 갈 곳 (search · 물체 · 회수통 approach) 둘레 kStandRadius 원 위를 5° 씩 (72 곳): 그 자리에 갈 곳을 바라보게 로봇 몸 (Nav2 footprint 사각형) 을 돌려 놓고
  //   그 안 지도 칸 중 빈 칸 (회색) 비율이 가장 큰 곳들 중 지금 자리에서 가장 가까운 곳 (사용자 2026-12-15 — cell · gate 대신, 로봇이 들어가야 하니 몸 크기로)
  const double kStandRadius = bin_stand_ ? 0.50 : 0.30;  // 회수통 approach 는 50 cm — 진입점에서 곧게 길게 들어가 되감을 길이 남는다 (30 cm 는 16 cm 만 남았다, 사용자 2026-12-16)
  constexpr double kStep = 5.0 * kPi / 180.0, kTie = 0.02;
  std::optional<srf_engine::msgs::OccupancyGrid> map;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    map = map_;
  }
  srf_engine::msgs::Point me{target.x, target.y, 0.0};
  try {
    const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
    me = {t.x, t.y, 0.0};
  } catch (const std::exception&) {
  }
  auto live = obstacles();  // 지금 보이는 상자. 갈 곳의 물체 자신 (12 cm 안) 은 장애물이 아니다
  std::erase_if(live, [&](const auto& p) { return std::hypot(p.x - target.x, p.y - target.y) < 0.12; });
  for (const auto& p : known_items(&target)) live.push_back(p);  // 옆 물건을 밟고 서지 않는다
  const auto shape = body();
  const auto open = [&](double x, double y, double yaw) {  // 그 자세의 몸 안 빈 칸 비율 (지도가 없으면 1). 상자에 닿으면 0, 가운데가 막혔으면 -1
    if (!map || map->info.resolution <= 0.0) return 1.0;
    if (!map_cells::on_floor(*map, x, y)) return -1.0;
    for (const auto& r : refused_stands_)
      if (std::hypot(r.x - x, r.y - y) < 0.12) return 0.0;
    const double res = map->info.resolution, c = std::cos(yaw), s = std::sin(yaw);
    for (const auto& p : live) {
      const double dx = p.x - x, dy = p.y - y;
      // 5 cm 여유: costmap 은 점이 든 칸 (5 cm) 을 통째로 막는다 — 딱 붙은 자리는 가서도 controller 가 못 돈다
      for (const double du : {-0.05, 0.0, 0.05})
        for (const double dv : {-0.05, 0.0, 0.05})
          if (inside_footprint(shape, c * dx + s * dy + du, -s * dx + c * dy + dv)) return 0.0;
    }
    int free = 0, all = 0;
    for (double u = -0.30; u <= 0.30; u += res / 2)
      for (double v = -0.30; v <= 0.30; v += res / 2)
        if (inside_footprint(shape, u, v)) ++all, free += map_cells::on_floor(*map, x + c * u - s * v, y + s * u + c * v);
    return all ? static_cast<double>(free) / all : 0.0;
  };
  struct Candidate {
    double x, y, open;
  };
  std::vector<Candidate> candidates;
  double best_open = -1.0;
  for (int k = 0; k < 72; ++k) {
    const double a = k * kStep, x = target.x + kStandRadius * std::cos(a), y = target.y + kStandRadius * std::sin(a);
    candidates.push_back({x, y, open(x, y, a + kPi)});  // 갈 곳을 바라본다
    best_open = std::max(best_open, candidates.back().open);
  }
  std::optional<srf_engine::msgs::Pose2D> goal;
  std::string how = "원 72 곳 중 가장 빈";
  if (axis) {  // 1 순위: 누운 물체의 장축 두 끝 (가까운 쪽부터) — 몸 사각형이 다 빈 칸이어야 한다
    std::vector<Candidate> ends;
    for (const double a : {*axis, *axis + kPi}) {
      const double x = target.x + kStandRadius * std::cos(a), y = target.y + kStandRadius * std::sin(a);
      ends.push_back({x, y, open(x, y, a + kPi)});
    }
    std::sort(ends.begin(), ends.end(), [&](const Candidate& p, const Candidate& q) { return std::hypot(p.x - me.x, p.y - me.y) < std::hypot(q.x - me.x, q.y - me.y); });
    for (const auto& e : ends)
      if (e.open >= 0.999) {
        goal = srf_engine::msgs::Pose2D{e.x, e.y, std::atan2(target.y - e.y, target.x - e.x)}, best_open = e.open, how = "장축 끝";
        break;
      }
  }
  if (!goal && heading) {  // 회수통 approach 마커: 갈 곳에서 마커 방향 (heading) 쪽 원 위 — 거기서 가운데 (갈 곳) 를 보고 곧게 들어간다. 몸 사각형이 다 빈 칸이면 가장 먼저
    //   (사용자 2026-12-15: approach 할 때는 approach 의 방향을 우선순위로, 가운데로)
    const double x = target.x + kStandRadius * std::cos(*heading), y = target.y + kStandRadius * std::sin(*heading), face = *heading + kPi;
    if (const double o = open(x, y, face); o >= 0.999) goal = srf_engine::msgs::Pose2D{x, y, face}, best_open = o, how = "마커 방향";
  }
  double nearest = 1e9;
  if (!goal)  // 장축 끝이 안 되면 (또는 서 있는 것 · 물체가 아닌 곳): 원 72 곳 중 가장 빈 곳들 중 가까운 곳
    for (const auto& c : candidates)
      if (c.open >= 0.0 && c.open >= best_open - kTie)
        if (const double d = std::hypot(c.x - me.x, c.y - me.y); d < nearest) nearest = d, goal = srf_engine::msgs::Pose2D{c.x, c.y, std::atan2(target.y - c.y, target.x - c.x)};
  // 디버깅: 갈 곳 둘레 원 (구역 goal_circle) · 고른 자리 (마커 goal_point) 를 지도에
  srf_engine::msgs::MapMarkers out;
  out.header = srf_engine::msgs::Header{now(), "map"};
  srf_engine::msgs::MapZone circle;
  circle.name = "goal_circle";
  circle.kind = "mission";
  circle.owner = "mission_manager";
  circle.shape = "sphere";
  circle.pose.position = srf_engine::msgs::Point{target.x, target.y, 0.0};
  circle.pose.orientation = srf_engine::math::from_yaw(0.0);
  circle.size = srf_engine::msgs::Vector3{kStandRadius, kStandRadius, 0.0};
  circle.persistent = false;
  circle.properties = {{"color", "#ffb000"}, {"label", "갈 곳 " + label}};
  out.zones.push_back(circle);
  if (goal) {
    srf_engine::msgs::MapMarker m;
    m.name = "goal_point";
    m.kind = "mission";
    m.owner = "mission_manager";
    m.persistent = false;
    m.pose.position = srf_engine::msgs::Point{goal->x, goal->y, 0.0};
    m.pose.orientation = srf_engine::math::from_yaw(goal->theta);
    m.scale = srf_engine::msgs::Vector3{0.0, 0.0, 0.0};  // 크기 0 = 뷰어가 점 (원 + 방향 선) 으로 그린다 — 8 cm 를 주면 확대할 때 사각형이 됐다
    char text[96];
    std::snprintf(text, sizeof(text), "via 진입점 (빈 칸 %.0f%%) → goal 은 원 가운데", best_open * 100);
    m.properties = {{"color", "#ff7a5c"}, {"label", how + " " + text}};  // 경로 (plan, #ff3d00) 와 같은 빨강 계열 — 조금 밝게
    out.markers.push_back(std::move(m));
  }
  try {
    (void)call_service<srf_engine::msgs::MapMarkers, srf_engine::msgs::Bool>("map_marker/upsert", out);
  } catch (const std::exception& e) {
    logger().warn("MissionManager: [설 자리] 마커를 못 올렸다: %s", e.what());
  }
  if (goal)
    logger().info("MissionManager: [설 자리] %s (%.2f, %.2f) 둘레 %.0f cm 원 — %s 곳 (몸 사각형 빈 칸 %.0f%%) (%.2f, %.2f) 방향 %.0f°", label.c_str(), target.x, target.y,
                  kStandRadius * 100, how.c_str(), best_open * 100, goal->x, goal->y, goal->theta * 180 / kPi);
  else
    logger().warn("MissionManager: [설 자리] %s (%.2f, %.2f) 둘레 %.0f cm 원에 설 자리가 없다 (모두 벽 속)", label.c_str(), target.x, target.y, kStandRadius * 100);
  return goal;
}

MissionManagerNode::Drive MissionManagerNode::drive_once(Handle& handle, int generation, const std::vector<srf_engine::msgs::Pose2D>& goals, bool look,
                                           std::string& error, const srf_engine::msgs::Point* aim, std::optional<double> axis, std::optional<double> heading) {
  double empty_since = -1.0;  // 들고 가는 중 빈손으로 잰 첫 시각
  srf_engine::msgs::Pose2D start;
  try {
    const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
    start = {t.translation.x, t.translation.y, srf_engine::math::yaw_of(t.rotation)};
  } catch (const std::exception& e) {
    error = std::string("로봇 위치 (map←base_link) 가 없다: ") + e.what();
    return Drive::Failed;
  }
  srf_engine::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
    found_.reset();
  }
  // 갈 곳마다 둘레 30 cm 원에서 설 자리 (stand_point) — cell · gate 없이 nav2 로 바로 (사용자 2026-12-15).
  //   원 위 설 자리는 경유지 (웨이포인트) 일 뿐이다 — 서는 곳 (회수통 approach · 탐색 자리 · goto) 이면 진짜 목적지 (goal) 는 찍은 그 지점이다 (navigate_through_poses 의 마지막 자세, 사용자 2026-12-16).
  //   물체 (aim 이 있다) 는 그 자리에 들어갈 수 없으니 원 위 설 자리가 마지막이다
  std::optional<CellPlan> plan = CellPlan{};
  if (exit_via_) {  // 회수통 approach 에서 나간다: 들어온 차례를 거꾸로 밟아 진입점 (50 cm 원 위) 까지 — 거기서부터 보통 주행 (사용자 2026-12-16 —
    //   경로 계획 후진은 칸막이에 "뒤 경로가 벽에 닿는다" 로 거부되거나 너무 많이 후진했다)
    const auto via = *exit_via_;
    exit_via_.reset();
    logger().info("MissionManager: [주행] 회수통에서 나간다 — 돈 자리까지 물러나 들어온 방향으로 서고 진입점 (%.2f, %.2f) 까지 곧게 물러난다", via.x, via.y);
    // 들어온 차례를 거꾸로: 통 앞면에서 통 쪽으로 돈 자리까지 곧게 물러나고 (앞면 앞에서 돌다 옆 칸막이 wall30 에 부딪혔다) →
    //   들어온 방향 (진입점 → approach) 으로 되돌아 서고 (돈 채 물러나 뒤 칸막이 wall28 에 부딪혔다) → 진입점까지 곧게 물러난다
    if (bin_turn_at_) try {
        const auto e = srf_engine::math::apply(srf_engine::math::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), *bin_turn_at_);
        if (e.x < -0.02) back_out(handle, generation, std::min(-e.x, 0.30));
      } catch (const std::exception&) {
      }
    bin_turn_at_.reset();
    try {
      const double yaw = srf_engine::math::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
      if (const double left = std::remainder(via.theta - yaw, 2 * kPi); std::abs(left) > 0.05) {
        room_to_turn(handle, generation);
        (void)turn(handle, generation, left, 0.5);
      }
    } catch (const std::exception&) {
    }
    // 들어온 방향으로 선 뒤에는 진입점까지 그 곧은 길 (들어온 길) 로 끝까지 물러난다 — 15 cm 만 물러나 칸 안 (y 0.65) 에서 nav 가 돌다 걸렸다 (seed 11, 2026-12-16)
    try {
      const auto e = srf_engine::math::apply(srf_engine::math::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), srf_engine::msgs::Point{via.x, via.y, 0.0});
      if (e.x < -0.02) back_out(handle, generation, std::min(-e.x, 0.60));
    } catch (const std::exception&) {
    }
    if (!alive(handle, generation)) return Drive::Stopped;
  }
  for (std::size_t i = 0; i < goals.size(); ++i) {
    const auto spot = stand_point(srf_engine::msgs::Point{goals[i].x, goals[i].y, 0.0}, std::to_string(i + 1) + "/" + std::to_string(goals.size()),
                                  i + 1 == goals.size() ? axis : std::nullopt, i + 1 == goals.size() ? heading : std::nullopt);
    if (!spot) {
      error = "갈 곳 둘레에 설 자리가 없다";
      return Drive::Failed;
    }
    plan->waypoints.push_back(*spot);
    plan->names.push_back(std::to_string(i + 1));
    last_entry_ = spot;
    if (aim == nullptr) {  // 진입점은 경유지, 목표는 원래 그 지점 — 방향은 진입점에서 들어가는 방향 그대로 (곧게)
      plan->waypoints.push_back({goals[i].x, goals[i].y, std::atan2(goals[i].y - spot->y, goals[i].x - spot->x)});
      plan->names.push_back(std::to_string(i + 1));
    }
  }
  last_stand_ = plan->waypoints.back();
  show_items(known_items(aim));
  double items_at = now();
  const auto nav = through_->send_goal(through_poses_goal(*plan, srf_engine::msgs::Header{now(), "map"}));
  if (!nav->accepted()) {
    error = "bt_navigator 가 거부";
    return Drive::Failed;
  }
  // 제자리 감시: 로봇 시간 40 s 동안 5 cm 도 못 옮겼으면 그만 (seed 7: 회수통 칸 안에서 Nav2 가 제자리 돌기만 7 분 — 실패로 끝내지도 않았다)
  srf_engine::msgs::Point stall_at{start.x, start.y, 0.0};
  double stall_since = now();
  double moved_at = now(), moved_yaw = start.theta;  // 마지막으로 2 cm · 0.1 rad 넘게 움직인 때 — 앞의 상자 때문에 섰나
  srf_engine::msgs::Point moved_from{start.x, start.y, 0.0};
  bool backed = false;  // 상자 앞에서 한 번 물러났다 (돌아갈 자리를 낸다)
  int wall_hits = 0;         // 앞이 지도 벽이라 물러난 횟수 — 두 번이면 같은 길로는 또 걸린다 (drive 가 벽에서 먼 우회점을 거친다)
  // 제자리 돌기 감시: 30 cm 안에서 몸이 한 바퀴 (360°) 넘게 돌았으면 그 목표는 그만 — 실기 (2026-12-08) gate 둘레에서 Nav2 가 3.4 분 동안
  //   26 바퀴를 돌았다 (위치 보정이 튀어 5 cm 제자리 감시는 계속 새로 시작했다). 회전은 localization 을 깨고, 깨진 위치가 다시 회전을 부른다
  srf_engine::msgs::Point spin_at{start.x, start.y, 0.0};
  double spin_yaw = std::numeric_limits<double>::quiet_NaN(), spun = 0.0;
  // 탐색 고개 훑기 — 공간 관심 지도 (interest_, map 10 cm 칸, 사용자 2026-12-09):
  //   검출 영상마다 화면 (FOV) 이 바닥에 닿는 칸을 갱신한다 — 찾는 물체가 잡힌 칸은 +dwell_hit, 봤는데 비었으면 -dwell_empty.
  //   훑는 속도는 지금 화면이 덮은 칸 중 가장 큰 점수로: 높으면 (물체가 있던 곳) 오래 보고, 비었던 곳은 빨리 넘어간다
  double sweep_phase = 0.0, view_score = 0.0;
  int dwell_seq = 0;
  auto sweep_last = std::chrono::steady_clock::now();
  // 대상에 가는 동안 (aim) RealSense 로 그 물체를 잡아 계속 본다 (사용자 2026-12-09) — lock on 과 같은 영상 추적:
  //   처음엔 마커 0.35 m 안의 같은 종류, 잡은 뒤엔 직전 화면 자리 (track_px) 의 상자. 0.6 m 안이거나 마커와 15 cm 넘게 다르면 nav 를 멈추고 lock on 으로
  int aim_seq = -1;
  std::optional<std::array<double, 2>> aim_px;
  std::optional<srf_engine::msgs::Point> aim_seen;
  if (aim) seen_at_.reset();
  while (true) {
    if (!alive(handle, generation)) {
      (void)nav->cancel();
      return Drive::Stopped;
    }
    if (now() - items_at > 1.0) items_at = now(), show_items(known_items(aim));  // 가는 동안 새로 찍힌 것 · 옮겨진 것
    // 고개 (사용자 2026-12-08): 대상에 가는 동안은 그 마커 쪽을 보고, 탐색 중에는 멀리 (수평) ~ 발밑 (1.0 rad 아래) 을 8 s 에 한 번 천천히 훑는다
    //   (보는 자세 그대로면 수평만 봐서 몸 앞 바닥의 물품을 못 봤다)
    if (look || aim) {
      std::array<double, 4> q{0.0, pose("cruise")[1], pose("cruise")[2], pose("cruise")[3]};
      if (aim) {
        try {
          const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            if (seen_seq_ != aim_seq) {
              aim_seq = seen_seq_;
              const srf_engine::msgs::Point ref = aim_seen ? *aim_seen : *aim;
              const auto off = [&](const SeenObject& o) {
                const auto w = srf_engine::math::apply(tf, o.base);
                return std::hypot(w.x - ref.x, w.y - ref.y);
              };
              const SeenObject* best = nullptr;
              for (const auto& o : seen_) {
                if (aim_category_.empty() ? !wanted_.count(o.category) : o.category != aim_category_) continue;
                if (aim_px ? std::hypot(o.cx - (*aim_px)[0], o.cy - (*aim_px)[1]) > pol_.lockon.track_px : off(o) > 0.35) continue;
                if (!best || off(o) < off(*best)) best = &o;
              }
              if (best) aim_px = std::array<double, 2>{best->cx, best->cy}, aim_seen = srf_engine::math::apply(tf, best->base);
            }
          }
          const auto e = srf_engine::math::apply(srf_engine::math::inverse(tf), aim_seen ? *aim_seen : *aim);
          if (pol_.head.aim_marker_while_driving && std::hypot(e.x, e.y) < pol_.head.aim_range_m) {
            q[0] = std::clamp(joint1_of(std::atan2(e.y, e.x + kArmYawX)), -pol_.head.pan_limit_rad, pol_.head.pan_limit_rad);
            q[3] = std::clamp(head_tilt_for(std::hypot(e.x, e.y), pol_.head.tilt_table), pol_.head.tilt_min, pol_.head.tilt_max);
          }
          if (aim_seen) {
            const bool close = std::hypot(e.x, e.y) < pol_.approach.standoff_m + pol_.approach.close_margin_m;
            const bool moved = std::hypot(aim_seen->x - aim->x, aim_seen->y - aim->y) > 0.15;
            if (close || moved) {
              (void)nav->cancel();
              seen_at_ = *aim_seen;
              show_target(seen_at_, aim_category_);
              logger().info("MissionManager: [접근] 눈으로 본 물체 (%.2f, %.2f) %.2f m — %s", aim_seen->x, aim_seen->y, std::hypot(e.x, e.y),
                            close ? "가깝다 → nav 를 멈추고 lock on 으로" : "마커와 15 cm 넘게 다르다 → 그 자리로 다시");
              return Drive::Arrived;
            }
          }
        } catch (const std::exception&) {
        }
      } else {
        const auto now_s = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(now_s - sweep_last).count();
        sweep_last = now_s;
        bool fresh = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (seen_seq_ != dwell_seq) dwell_seq = seen_seq_, fresh = true;
        }
        if (fresh) view_score = update_interest();
        // 점수 0 = 보통 속도, + 면 1/(1+gain·점수) 로 느리게 (머문다), - 면 최대 2 배 빠르게
        const double speed = view_score >= 0.0 ? 1.0 / (1.0 + pol_.head.dwell_gain * view_score) : std::min(2.0, 1.0 - 0.5 * pol_.head.dwell_gain * view_score);
        sweep_phase += 2.0 * kPi * dt / std::max(pol_.head.search_sweep_period_s, 0.1) * speed;
        q[3] = !pol_.head.search_tilt_sweep ? pose("cruise")[3] : 0.5 * (pol_.head.search_tilt_low + pol_.head.search_tilt_high) - 0.5 * (pol_.head.search_tilt_high - pol_.head.search_tilt_low) * std::cos(sweep_phase);  // 0.7 (수평) → 1.7 (발밑) → 0.7
      }
      srf_engine::msgs::JointState head;
      head.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
      head.position = {q[0], q[1], q[2], q[3], pol_.pick.grip_open};
      publish<srf_engine::msgs::JointState>("arm_joint_command_mission", head);  // joint_state_mux (50) — MoveIt (10) 보다 앞
      head_held_ = true;
    }
    try {
      const auto p = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
      if (std::hypot(p.x - stall_at.x, p.y - stall_at.y) > pol_.drive.stall_move_m) {
        stall_at = {p.x, p.y, 0.0}, stall_since = now();
        set_waiting("");
      }
    } catch (const std::exception&) {
    }
    try {
      const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
      const double yaw = srf_engine::math::yaw_of(tf.rotation);
      if (std::hypot(tf.translation.x - spin_at.x, tf.translation.y - spin_at.y) > pol_.drive.spin_radius_m) {
        spin_at = {tf.translation.x, tf.translation.y, 0.0}, spun = 0.0;
      } else if (!std::isnan(spin_yaw)) {
        spun += std::abs(std::remainder(yaw - spin_yaw, 2.0 * kPi));
      }
      spin_yaw = yaw;
      if (std::hypot(tf.translation.x - moved_from.x, tf.translation.y - moved_from.y) > 0.02 || std::abs(std::remainder(yaw - moved_yaw, 2.0 * kPi)) > 0.1)
        moved_from = {tf.translation.x, tf.translation.y, 0.0}, moved_yaw = yaw, moved_at = now();
      if (spun > pol_.drive.spin_limit_deg * kPi / 180.0) {
        logger().warn("MissionManager: [주행] %.0f cm 안에서 몸이 %.0f° 돌았다 (제자리 돌기) → 이 목표는 그만", pol_.drive.spin_radius_m * 100.0, spun * 180.0 / kPi);
        (void)nav->cancel();
        base(0.0);
        error = "제자리에서 한 바퀴 넘게 돌았다";
        return Drive::Failed;
      }
    } catch (const std::exception&) {
    }
    // 앞의 상자 (지도 벽 · 회수통이 아닌 것) 에 서 있다: 치우지 않는다. 충돌 감시가 세워 둔 채 길을 다시 내기를 (bt_navigator) 기다리고,
    //   8 s 가 지나면 한 번 물러나 돌 자리를 낸다. blocked_wait_s 가 지나도 그대로면 이 목표는 그만 (부른 쪽이 뒤로 미룬다). 가는 목표 물체 (aim) 자신은 막은 것이 아니다
    const auto box = now() - moved_at > 2.0 ? blocker(pol_.drive.stop_x_m) : std::nullopt;
    const bool boxed = box && (!aim || std::hypot(box->x - aim->x, box->y - aim->y) > 0.12);
    if (boxed) {
      if (!wait_blocked("앞을 상자가 막았다")) {
        (void)nav->cancel();
        error = "길이 막혔다: 앞을 상자가 막았다";
        return Drive::Failed;
      }
      if (!backed && now() - moved_at > 8.0) {
        backed = true;
        if (!make_room(handle, generation, pol_.drive.wall_backoff_m)) back_out(handle, generation, pol_.drive.wall_backoff_m);
      }
      stall_since = now();
    }
    // 못 움직이고 선 지 stall_s 의 40 % (8 s) — 교착: 앞이 벽이면 물러나 돌 자리를 낸다. 20 s 를 다 기다려 물러나기만 했다 (사용자 2026-12-14)
    if (!boxed && now() - stall_since > pol_.drive.stall_s * 0.4) {
      if (const auto f = front(); f && f->x < pol_.drive.stop_x_m + 0.05) {
        srf_engine::msgs::Point at = *f;
        try {
          at = srf_engine::math::apply(tf_buffer_.lookup_transform("map", "base_link").transform, *f);
        } catch (const std::exception&) {
        }
        // 앞 점에서 cell_edge_margin_m (8 cm) 안에 지도의 막힌 칸 (벽 · 회수통) 이 있으면 벽이다 — 벽 앞에서는 기다려도 비키지 않는다
        bool inside = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (map_) {
            inside = true;
            const double m = pol_.drive.cell_edge_margin_m;
            for (double dx = -m; inside && dx <= m + 1e-9; dx += 0.02)
              for (double dy = -m; inside && dy <= m + 1e-9; dy += 0.02)
                if (std::hypot(dx, dy) <= m && !map_cells::on_floor(*map_, at.x + dx, at.y + dy)) inside = false;
          }
        }
        if (!inside) {
          logger().warn("MissionManager: [주행] 앞 %.2f m 를 막은 것은 벽이다 (지도 벽 8 cm 안) → 물러나 돌 자리를 낸다", f->x);
          if (!make_room(handle, generation, pol_.drive.wall_backoff_m)) back_out(handle, generation, pol_.drive.wall_backoff_m);
          if (++wall_hits >= 2) {  // 경로가 벽 끝을 스친다 (팽창 0.1 m) — 물러나도 같은 길로 다시 걸렸다 (seed 11 칸막이 끝, 2026-12-16)
            (void)nav->cancel();
            base(0.0);
            error = "벽 모서리에 두 번 걸렸다";
            return Drive::Failed;
          }
          stall_since = now();
          continue;
        }
        logger().warn("MissionManager: [주행] 앞 %.2f m 가 막혔다 → 물러나 다시", f->x);
        if (!make_room(handle, generation, pol_.drive.wall_backoff_m)) back_out(handle, generation, pol_.drive.wall_backoff_m);
        stall_since = now();
        continue;
      } else {
        // 라이다에 안 걸리는 낮은 것 (쓰러진 박스 3~5 cm — seed 14~19) 에 몸이 걸려 섰다 → 물러나 손목 카메라로 앞 바닥을 보게 한다
        //   (검출기가 마커를 찍으면 길이 그것을 돌아간다)
        logger().warn("MissionManager: [주행] 라이다에 안 걸리는 낮은 것에 걸려 섰다 → 20 cm 물러나 앞을 본다");
        if (!make_room(handle, generation, pol_.drive.low_obstacle_backoff_m)) back_out(handle, generation, pol_.drive.low_obstacle_backoff_m);
        std::string ignore;
        (void)arm_pose(handle, generation, {}, "cruise", ignore);
        for (int k = 0; k < 10 && alive(handle, generation); ++k) {
          base(0.0);
          sim_sleep(0.1);
        }
        stall_since = now();
        continue;
      }
    }
    // 20 s (전에는 40 s): 실기 (2026-12-08) 낮은 것에 걸려 물러난 뒤 Nav2 가 0 만 내며 35 s 서 있었다
    if (now() - stall_since > pol_.drive.stall_s) {
      (void)nav->cancel();
      base(0.0);
      error = "20 초 동안 5 cm 도 못 움직였다";
      return Drive::Failed;
    }
    if (look) {
      // 탐색 길에 찾는 것이 보였다 → 탐색 경로를 멈추고 그 물체로 (collect: 설 자리로 cell 경로 → lock on → 집기 → 회수통 → 이 탐색 점으로 다시)
      if (auto t = visible_target()) {
        std::lock_guard<std::mutex> lock(mutex_);
        found_ = std::move(t);
        (void)nav->cancel();
        return Drive::Found;
      }
    }
    const auto done = nav->result(0.1);
    if (done.status != srf_engine::GoalStatus::Accepted) {
      // bt_navigator 는 길을 못 내도 Succeeded 로 끝내고 결과의 error_code 에 담는다 — 그것도 실패다
      const auto* r = std::any_cast<srf_nav::NavigateThroughPosesResult>(&done.result);
      if (done.status == srf_engine::GoalStatus::Succeeded && r && r->error_code == srf_nav::NavigateThroughPosesResult::NONE) return Drive::Arrived;
      error = r && !r->error_msg.empty() ? r->error_msg : "bt_navigator 가 멈췄다 (code " + std::to_string(r ? r->error_code : -1) + ")";
      return Drive::Failed;
    }
    if (carrying_) {  // 들고 가는 중: 걸음마다 아직 쥐고 있나 (v1 still_holding) — 빈손이 1 s 넘게 이어져야 떨어뜨린 것
      //   (한 번 잰 전류 0 으로 떨어뜨렸다 하고 넣기를 그만둬, 쥔 종이팩을 든 채 다음 탐색으로 갔다 — 사용자 2026-12-14. 연성 물품은 닿음이 잠깐씩 끊긴다)
      std::string why;
      const auto held = holding(why);
      if (!held || *held) empty_since = -1.0;
      else if (empty_since < 0.0) empty_since = now();
      if (empty_since >= 0.0 && now() - empty_since > 1.0) {
        (void)nav->cancel();
        error = "들고 가다 떨어뜨렸다 (" + why + ")";
        logger().warn("MissionManager: %s → 서서 차체 위를 쓸어 낸다 (상판에 떨어졌으면 바닥으로 — 분리수거가 가까운 마커로 다시 간다)", error.c_str());
        base(0.0);
        clear_deck(handle, generation);  // 상판에 실린 캔을 210 s 싣고 다니다 회수통 앞에 떨궈 못 찾았다 (사용자 2026-12-14)
        return Drive::Failed;
      }
    }
    bool near_goal = false;  // 마지막 자리 둘레에서는 제자리에서 방향만 맞춘다 — 그때 앞에 든 물체는 길을 막은 것이 아니다
    try {
      const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
      near_goal = std::hypot(goals.back().x - t.x, goals.back().y - t.y) < pol_.drive.near_goal_m;
    } catch (const std::exception&) {
    }
    // 낮게 누운 물품은 라이다 (바닥 위 13 cm) 에 안 걸려 그대로 밀고 갔다 (seed 9·10: 벽 · 구석 · 통 앞으로 밀어 넣어 못 집었다)
    //   → 몸 바로 앞 (0.15 ~ 0.40 m, 몸 폭) 에 찾는 종류 마커가 있으면 서서 그것부터 집는다
    // 그냥 가는 길 (탐색 1번 첫 길 · 처음 자리로: look·aim 둘 다 없음) 은 물품을 집으러 서지 않는다 (사용자 2026-12-09)
    const bool transit = !look && aim == nullptr;
    if (!near_goal && !carrying_ && !transit) {
      try {
        const auto base_from_map = srf_engine::math::inverse(tf_buffer_.lookup_transform("map", "base_link").transform);
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& m : markers_.markers) {
          const auto category = prop(m, "category");
          if (m.kind != "dynamic" || category == "obstacle" || !wanted_.count(category)) continue;
          // 넘긴 것 (lock on 에서 눈에 안 보였다) 은 길을 막은 것으로 안 본다 — 실기 (2026-12-08): 몸 앞 0.22 m 에 넘긴 pet 마커가 붙어 있어
          //   다른 대상으로 돌다 서고 다시 돌기를 되풀이했다 (사용자: "회전을 왜 자꾸 하냐")
          if (skipped_.count(m.name)) continue;
          // 지금 일부러 그 물체 앞으로 가는 중이면 (aim) 그 마커는 막은 것이 아니다 — 실기 (2026-12-10): 마커는 몸 앞 0.3 m, 눈 (depth) 은 0.9 m 로 재
          //   lock on 이 "멀다 → cell 경로" 를 내면 여기서 바로 Found 로 서서 4번 제자리였다
          if (aim && std::hypot(m.pose.position.x - aim->x, m.pose.position.y - aim->y) < pol_.drive.aim_self_m) continue;
          const auto e = srf_engine::math::apply(base_from_map, m.pose.position);
          if (e.x < 0.15 || e.x > 0.40 || std::abs(e.y) > 0.17) continue;
          logger().info("MissionManager: [주행] 몸 앞 (%.2f, %.2f) 에 %s — 밀고 가지 않게 서서 집는다", e.x, e.y, m.name.c_str());
          found_ = Target{m.name, category, m.pose.position, srf_engine::math::yaw_of(m.pose.orientation), m.scale};
          (void)nav->cancel();
          base(0.0);
          return Drive::Found;
        }
      } catch (const std::exception&) {
      }
    }
  }
}

MissionManagerNode::Drive MissionManagerNode::look_around(Handle& handle, int generation, std::string& error, const std::function<bool()>& stop) {
  const auto seen = [&] {
    if (stop) return stop();
    auto t = visible_target();
    std::lock_guard<std::mutex> lock(mutex_);
    found_ = std::move(t);
    return found_.has_value();
  };
  // 몸은 되도록 안 돌린다 (사용자 지시 2026-12-07: 실기에서 너무 많이 돌았다 — 탐색은 매니퓰레이터로, 몸은 느리게):
  //   joint1 을 ±kLookPan (150°) 까지 돌려 세 높이로 거의 한 바퀴를 팔로 본다. 못 간 자세가 있으면 그때만 몸을 천천히 반 바퀴 돌려 한 번 더
  const auto t0 = std::chrono::steady_clock::now();
  const double kLookPan = pol_.search.look_pan_rad;  // joint1 한계 2.83 안
  bool missed = false;
  for (int quarter = 0; quarter < 2; ++quarter) {
    {
      // 팔 높이 세 단 (사용자 지시 2026-12-07: 손목만 까딱이지 말고 joint2·3 으로): high 왼→오, middle 오→왼, low 왼→오
      // 셋 다 팔꿈치를 들고 어깨를 세워 카메라를 높인다 (사용자 지시 2026-12-07: 낮게 숙이면 차체에 걸렸다). 아래로 보는 각 = joint2+3+4
      const auto& kHeights = pol_.search.look_heights;  // {{-0.8, -0.3, 1.1},   // high: 수평 (멀리)
                                                                     //  {-0.5, -0.3, 1.3},   // middle: 0.5 rad 아래
                                                                     //  {-0.2, -0.3, 1.5}}  // low: 1.0 rad 아래 (몸 가까운 바닥)
      const std::array<double, 6> kPans{kLookPan, -kLookPan, -kLookPan, kLookPan, kLookPan, -kLookPan};
      for (std::size_t step = 0; step < kPans.size() && step / 2 < kHeights.size(); ++step) {
        const auto& h = kHeights[step / 2];
        // 같은 끝에서 높이만 바꾸는 걸음은 한 번에, 끝에서 끝으로 훑는 걸음은 다섯으로 나눠 걸음마다 확인한다
        //   (한 번에 끝까지 훑으면 그동안 본 것을 다 훑고 나서야 확인했다)
        const double from = step == 0 ? kPans[0] : kPans[step - 1], to = kPans[step];
        const int parts = from == to ? 1 : std::max(1, pol_.search.look_steps);  // 0.52 rad 씩 — 손목 카메라 화각 안에서 겹치게
        for (int k = 1; k <= parts; ++k) {
          srf_manipulation::MoveGroupGoal goal;
          goal.joint_goal = {from + (to - from) * k / parts, h[0], h[1], h[2]};
          goal.grip = pol_.pick.grip_open;
          goal.speed = pol_.search.look_speed;
          goal.cartesian = false;
          if (!arm(handle, generation, goal, error)) {
            if (!alive(handle, generation)) return Drive::Stopped;
            logger().info("MissionManager: [둘러보기] 자세 (%.2f, %.2f, %.2f, %.2f) 는 못 간다 (%s) — 건너뛴다", goal.joint_goal[0], h[0], h[1], h[2], error.c_str());
            error.clear();
            missed = true;
            continue;
          }
          std::this_thread::sleep_for(std::chrono::duration<double>(pol_.search.look_pause_s));  // 검출 왕복 ~0.2 s (벽시계 — 검출기는 배속을 모른다)
          if (seen()) return Drive::Found;
        }
      }
      if (quarter == 1 || !missed || !pol_.search.body_half_turn) break;  // 팔로 다 봤으면 몸은 안 돈다
      logger().info("MissionManager: [둘러보기] 팔로 못 본 쪽이 있다 → 몸을 천천히 반 바퀴");
      if (!turn(handle, generation, kPi, pol_.search.body_turn_speed)) {
        if (!alive(handle, generation)) return Drive::Stopped;
        logger().info("MissionManager: 여기서는 몸을 돌릴 수 없다 — 고개로만 본다");
      }
      if (seen()) return Drive::Found;
    }
  }
  logger().info("MissionManager: [둘러보기] 한 바퀴 다 봤다 (%.1f s 벽시계) — 고른 것 없음",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  srf_manipulation::MoveGroupGoal back;
  back.joint_goal = {pose("cruise")[0], pose("cruise")[1], pose("cruise")[2], pose("cruise")[3]};
  back.speed = pol_.pick.arm_fast;
  back.cartesian = false;
  if (!arm(handle, generation, back, error)) return alive(handle, generation) ? Drive::Failed : Drive::Stopped;
  return Drive::Arrived;
}

bool MissionManagerNode::turn(Handle& handle, int generation, double radians, double speed) {
  double last = 0.0, turned = 0.0;
  try {
    last = srf_engine::math::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
  } catch (const std::exception&) {
    return false;
  }
  const double started = now();  // 로봇 시간 (시뮬레이터 배속을 올려도 같은 뜻)
  bool ok = false;
  while (alive(handle, generation) && now() - started < 10.0) {
    double yaw = last;
    try {
      yaw = srf_engine::math::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
    } catch (const std::exception&) {
    }
    turned += std::remainder(yaw - last, 2.0 * kPi);
    last = yaw;
    if (std::abs(turned) >= std::abs(radians) - 0.05) {
      ok = true;
      break;
    }
    // 서는 데 드는 0.15 s 만큼 앞을 본다
    if (would_touch(0.0, std::copysign(std::min(0.05 + 0.15 * speed, std::abs(radians) - std::abs(turned)), radians))) {
      double near = 10.0;
      for (const auto& p : blocked_cells()) near = std::min(near, std::hypot(p.x, p.y));
      logger().info("MissionManager: [회전] 더 돌면 몸이 벽 · 상자에 닿는다 (가장 가까운 칸 %.2f m)", near);
      break;
    }
    srf_engine::msgs::Twist twist;
    twist.angular.z = radians > 0.0 ? speed : -speed;  // 기본 1.6 빠르게 (사용자 지시 2026-12-07) — 로봇 최대 1.82
    publish<srf_engine::msgs::Twist>("cmd_vel_nav", twist, srf_engine::QOS_COMMAND);
    sim_sleep(0.05);
  }
  publish<srf_engine::msgs::Twist>("cmd_vel_nav", srf_engine::msgs::Twist{}, srf_engine::QOS_COMMAND);
  const double took = now() - started;
  logger().info("MissionManager: [회전] %.0f° 중 %.0f° 돌았다, %.1f s (평균 %.2f rad/s)%s", radians * 180.0 / kPi, turned * 180.0 / kPi, took,
                took > 0.0 ? std::abs(turned) / took : 0.0, ok ? "" : " — 못 다 돌았다");
  return ok;
}

std::optional<MissionManagerNode::Target> MissionManagerNode::visible_target() {
  srf_engine::msgs::Point at;
  srf_engine::msgs::Transform base_tf;
  try {
    base_tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    at = {base_tf.translation.x, base_tf.translation.y, 0.0};
  } catch (const std::exception&) {
    return std::nullopt;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  skip_ghosts();
  // 지도 어디든 찍힌 찾는 물체 (known_first_m 안) 가 있으면 탐색 길을 멈추고 그리로 (사용자 2026-12-09)
  const auto* m = pick_target(markers_, wanted_, skipped_, at.x, at.y, std::max(pol_.search.see_range_m, pol_.search.known_first_m));
  if (!m) {  // 지금 프레임에 찾는 종류가 보인다: 마커가 두 번 쌓이길 기다리지 않고 그 자리 마커로 바로 (눈으로 본 것 = lock on 시작)
    double best_d = pol_.search.candidate_match_m;
    for (const auto& o : seen_) {
      if (!wanted_.count(o.category) || std::hypot(o.base.x, o.base.y) >= pol_.search.see_range_m) continue;
      const auto w = srf_engine::math::apply(base_tf, o.base);
      for (const auto& k : markers_.markers) {
        if (k.owner != "object_detector" || prop(k, "category") != o.category || skipped_.count(k.name)) continue;
        const double d = std::hypot(k.pose.position.x - w.x, k.pose.position.y - w.y);
        if (d < best_d) best_d = d, m = &k;
      }
    }
    if (m) logger().info("MissionManager: [후보] 지금 프레임에 %s 가 보인다 → 마커 %s 로 바로 (본 %s)", prop(*m, "category").c_str(), m->name.c_str(), prop(*m, "seen").c_str());
  }
  {  // 진단: 후보가 바뀔 때만 — 찾는 종류 마커마다 거리 · 본 횟수 · 넘긴 것
    std::string list;
    for (const auto& k : markers_.markers) {
      if (k.owner != "object_detector" || !wanted_.count(prop(k, "category"))) continue;
      const double d = std::hypot(k.pose.position.x - at.x, k.pose.position.y - at.y);
      list += " " + k.name + "(" + std::to_string(d).substr(0, 4) + "m,본" + prop(k, "seen") + (skipped_.count(k.name) ? ",넘김@" + std::to_string(skipped_.at(k.name)) : "") + (d >= pol_.search.see_range_m ? ",멂" : "") + ")";
    }
    if (list != last_candidates_) {
      last_candidates_ = list;
      logger().info("MissionManager: [후보] %s → %s", list.empty() ? "없음" : list.c_str(), m ? m->name.c_str() : "고른 것 없음");
    }
  }
  if (!m) return std::nullopt;
  return Target{m->name, prop(*m, "category"), m->pose.position, srf_engine::math::yaw_of(m->pose.orientation), m->scale};
}

std::optional<MissionManagerNode::Target> MissionManagerNode::refresh(const Target& t, double radius) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& m : markers_.markers) {
    if (m.name == t.name) return Target{m.name, t.category, m.pose.position, srf_engine::math::yaw_of(m.pose.orientation), m.scale};
  }
  // 이름이 바뀌었다 (검출기가 마커를 합치거나 다수결로 종류 이름을 고친다): 그 자리 15 cm 안의 같은 종류 마커로 이어 간다
  const srf_engine::msgs::MapMarker* best = nullptr;
  double best_d = radius;
  for (const auto& m : markers_.markers) {
    if (m.owner != "object_detector" || prop(m, "category") != t.category) continue;
    const double d = std::hypot(m.pose.position.x - t.map.x, m.pose.position.y - t.map.y);
    if (d < best_d) best = &m, best_d = d;
  }
  if (!best) return std::nullopt;
  return Target{best->name, t.category, best->pose.position, srf_engine::math::yaw_of(best->pose.orientation), best->scale};
}

std::optional<bool> MissionManagerNode::holding(std::string& why) {
  double grip = 0.0, current = std::numeric_limits<double>::quiet_NaN();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!joints_) return std::nullopt;
    grip = (*joints_)[4];
    current = grip_current_;
  }
  why = "그리퍼 " + std::to_string(grip * 1000.0).substr(0, 5) + " mm · 전류 " + (std::isnan(current) ? std::string("?") : std::to_string(current).substr(0, 5)) + " A";
  // 깊이 (손끝 둘레 5 cm 의 점 수) 는 기록만 한다 — 판정에 쓰면 열린 손 앞 물체를 쥔 것으로 봤다
  int points = -1;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (now() - held_at_ < 1.0) points = held_points_;
  }
  double tip_up = -1.0;
  try {
    tip_up = tf_buffer_.lookup_transform("base_footprint", "end_effector_link").transform.translation.z;
  } catch (const std::exception&) {
  }
  if (points >= 0) why += " · 깊이 점 " + std::to_string(points) + (tip_up > 0.08 ? " (손끝 바닥 위 " + std::to_string(static_cast<int>(tip_up * 100)) + " cm)" : "");  // 기록만
  // 쥐었나는 그리퍼 부하 (전류) 로 (사용자 2026-12-14) — 깊이 점으로 "쥐고 있다" 를 더했더니 열린 손 앞 페트를 쥔 것으로 봐 VLA 를 닫기 전에 멈췄다.
  //   들고 가다 전류가 잠깐 0 으로 튀는 것은 drive 가 빈손이 1 s 넘게 이어져야 떨어뜨린 것으로 본다. 전류를 모르면 끝까지 닫혔나로
  if (!std::isnan(current)) return current >= pol_.pick.hold_current_a;
  if (grip < pol_.pick.empty_grip) return std::nullopt;  // 끝까지 닫혔다 — 얇은 것을 쥐었을 수도 (눈으로 본다)
  return true;
}

bool MissionManagerNode::still_on_floor(const std::string& category, const srf_engine::msgs::Point& spot) {
  // 집은 자리 (map) 의 트랙 (object_detector/tracks) 으로 본다: 집은 뒤에 다시 보였으면 (검출 · depth 덩어리 — 검출이 깜빡여도) 아직 있다.
  //   그 자리 트랙이 지워졌거나 (depth 로 빈 바닥) floor_check_s 동안 다시 안 보이면 없다 (쥐었다). 예전: 새 영상 두 장에 검출이 없으면 없다 — 깜빡임에 속았다
  //   물품 트랙은 종류가 섞일 수 있어 (object_marks: 캔 · 페트 헛갈림) 물품이면 다 본다
  const bool item = category != "obstacle" && category != "bin";
  const double from = now();
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(pol_.pick.floor_check_s));
  while (std::chrono::steady_clock::now() < give_up) {
    srf_engine::Json tracks;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      tracks = tracks_;
    }
    bool listed = false;
    for (const auto& t : tracks.as_array()) {
      const auto kind = t["category"].as_string();
      const auto& at = t["at"].as_array();
      if (t["state"].as_string() == "memory" || at.size() < 2) continue;
      if (item ? (kind == "obstacle" || kind == "bin") : kind != category) continue;
      if (std::hypot(at[0].as_double() - spot.x, at[1].as_double() - spot.y) >= pol_.pick.floor_match_m) continue;
      listed = true;
      if (t["last_seen"].as_double() > from) return true;
    }
    if (!listed) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return false;
}

void MissionManagerNode::skip_ghosts() {
  for (const auto& m : markers_.markers) {
    if (m.owner != "object_detector" || skipped_.count(m.name)) continue;
    const auto category = prop(m, "category");
    // 세 번: 두 번이면 진짜 페트 (투명 — 가까이서 잘 안 잡힌다) 를 헛것으로 봤다 (seed 30)
    const bool ghost = std::any_of(ghosts_.begin(), ghosts_.end(), [&](const Ghost& g) {
      return g.count >= pol_.search.ghost_min_count && g.category == category && std::hypot(g.x - m.pose.position.x, g.y - m.pose.position.y) < pol_.search.ghost_match_m;
    });
    if (!ghost) continue;
    int seen = 0;
    try {
      seen = std::stoi(prop(m, "seen"));
    } catch (const std::exception&) {
    }
    skipped_[m.name] = seen;  // 5번 더 보이면 다시 고른다 (진짜 물체면) — 헛것은 이름이 바뀌어 거의 다시 안 온다
  }
}

// 떨어뜨린 물체가 차체 위에 얹혔을 수 있다: 라이다 (x -0.024) 뒤 차체 윗면 (base_link z 0.094) 을 가운데 → 바깥으로 좌우 두 줄씩 그어 바닥으로 쳐낸다
void MissionManagerNode::clear_deck(Handle& handle, int generation) {
  constexpr double kDeckZ = 0.094 + 0.035;
  int done = 0;
  for (const double x : {-0.10, -0.16}) {
    for (const double side : {1.0, -1.0}) {
      std::string why;
      if (!alive(handle, generation)) return;
      if (!arm_to(handle, generation, {x, side * 0.03, kDeckZ + 0.05}, pol_.pick.grip_open, pol_.pick.arm_sweep, why, 60.0) ||
          !arm_to(handle, generation, {x, side * 0.03, kDeckZ}, pol_.pick.grip_open, pol_.pick.arm_sweep, why, 60.0) ||
          !arm_to(handle, generation, {x, side * 0.20, kDeckZ}, pol_.pick.grip_open, pol_.pick.arm_sweep, why, 60.0)) {
        logger().info("MissionManager: [차체 쳐내기] (%.2f, %s) 줄은 못 갔다: %s", x, side > 0 ? "왼" : "오른", why.c_str());
        continue;
      }
      ++done;
    }
  }
  logger().info("MissionManager: [차체 쳐내기] 4줄 중 %d줄 그었다", done);
  std::string why;
  (void)arm_pose(handle, generation, {}, "cruise", why);
}

// 회수통 칸에서 나올 때도 직각으로: 칸 앞 빈 자리 (kSquareBack) 만큼 똑바로 뒤로 (9 cm 만 물러나 칸 안에서 돌다가 칸막이에 걸려 바퀴가 헛돌고 방향 추정이 43° 틀어졌다)
void MissionManagerNode::settle(Handle& handle, int generation, const srf_engine::msgs::Pose2D& goal) {
  // nav2 가 도착 허용 (xy_goal_tolerance 20 cm) 안에서 섰다 — 설 자리까지 남은 거리를 곧게 마저 간다: 그 점을 보고 돌기 → 직진 (앞 라이다로 막히면 선다) → 목표 방향으로 돌기.
  //   20 cm 덜 와 물체가 팔 닿는 거리 (30 cm) 밖이었다 (몸 앞 45 cm, 사용자 2026-12-15)
  for (int pass = 0; pass < 2 && alive(handle, generation); ++pass) {
    srf_engine::msgs::Transform tf;
    try {
      tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    } catch (const std::exception&) {
      return;
    }
    const auto e = srf_engine::math::apply(srf_engine::math::inverse(tf), srf_engine::msgs::Point{goal.x, goal.y, 0.0});
    const double dist = std::hypot(e.x, e.y);
    if (dist < 0.03) break;
    const double facing = std::atan2(e.y, e.x);
    const bool behind = std::abs(facing) > kPi / 2;  // 뒤쪽이면 돌지 않고 물러난다
    // 제자리에서 돌면 몸 뒤 모서리가 0.24 m 원을 쓴다 — 그 안에 벽 · 상자가 있으면 마저 가지 않는다 (벽에 붙은 페트 앞에서 돌다 벽에 세 번, seed 11 2026-12-16)
    if (crowded(0.24)) {
      logger().info("MissionManager: [설 자리] nav 가 %.0f cm 앞에서 섰다 — 몸 둘레 0.24 m 안에 벽 · 상자라 돌지 않고 여기서 멈춘다", dist * 100);
      return;
    }
    if (!turn(handle, generation, behind ? std::remainder(facing + kPi, 2 * kPi) : facing, 0.5)) return;
    logger().info("MissionManager: [설 자리] nav 가 %.0f cm 앞에서 섰다 → 곧게 %s", dist * 100, behind ? "물러난다" : "다가간다");
    if (behind) {
      back_out(handle, generation, dist);
      continue;
    }
    for (int k = 0; alive(handle, generation) && k < static_cast<int>(dist / 0.006); ++k) {  // 0.06 m/s × 0.1 s
      if (const auto f = front(); f && f->x < pol_.drive.stop_x_m) break;  // 앞이 막혔다
      base(0.06);
      sim_sleep(0.1);
    }
    base(0.0);
  }
  try {
    const double yaw = srf_engine::math::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
    if (const double left = std::remainder(goal.theta - yaw, 2 * kPi); std::abs(left) > 0.05) (void)turn(handle, generation, left, 0.5);
  } catch (const std::exception&) {
  }
}

bool MissionManagerNode::crowded(double radius) {
  srf_engine::msgs::Transform tf, scan_tf;
  std::optional<srf_engine::msgs::LaserScan> scan;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    scan = scan_;
  }
  try {
    tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    if (scan) scan_tf = tf_buffer_.lookup_transform("base_link", scan->header.frame_id).transform;
  } catch (const std::exception&) {
    return false;
  }
  if (scan && scan->angle_increment != 0.0)
    for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
      const double r = scan->ranges[i], a = scan->angle_min + static_cast<double>(i) * scan->angle_increment;
      if (!std::isfinite(r) || r <= scan->range_min) continue;
      const auto p = srf_engine::math::apply(scan_tf, srf_engine::msgs::Point{r * std::cos(a), r * std::sin(a), 0.0});
      if (std::hypot(p.x, p.y) <= radius) return true;
    }
  std::lock_guard<std::mutex> lock(mutex_);
  for (double dx = -radius; map_ && dx <= radius + 1e-9; dx += 0.04)
    for (double dy = -radius; dy <= radius + 1e-9; dy += 0.04)
      if (std::hypot(dx, dy) <= radius && !map_cells::on_floor(*map_, tf.translation.x + dx, tf.translation.y + dy)) return true;
  return false;
}

// bin_30 approach 는 서쪽 짧은 벽 끝 (1.58, 0.50) 과 칸막이 끝 (2.10, 0.40 · 0.62) 사이 52 cm — 몸 뒤 모서리가 0.26 m 원을 쓰니 조금만 비켜 서도
//   돌다 벽에 닿았다 (wall28 · wall36 감점, 시험 2026-12-17). 지금 방향으로만 (옆으로는 못 간다) 앞뒤 12 cm 안에서 지도 벽과 가장 먼 곳으로 옮긴다
void MissionManagerNode::room_to_turn(Handle& handle, int generation) {
  if (pol_.drive.check_body) return (void)make_room(handle, generation, 0.12);
  srf_engine::msgs::Transform tf;
  try {
    tf = tf_buffer_.lookup_transform("map", "base_link").transform;
  } catch (const std::exception&) {
    return;
  }
  const double yaw = srf_engine::math::yaw_of(tf.rotation);
  const auto clearance = [&](double x, double y) {  // 지도 벽까지 (0.40 m 까지만 본다)
    double best = 0.40;
    for (double dx = -0.40; dx <= 0.40 + 1e-9; dx += 0.02)
      for (double dy = -0.40; dy <= 0.40 + 1e-9; dy += 0.02)
        if (const double d = std::hypot(dx, dy); d < best && !map_cells::on_floor(*map_, x + dx, y + dy)) best = d;
    return best;
  };
  double here = 0.0, best = 0.0, best_s = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!map_) return;
    here = best = clearance(tf.translation.x, tf.translation.y);
    for (double s = -0.12; s <= 0.12 + 1e-9; s += 0.02)
      if (const double c = clearance(tf.translation.x + s * std::cos(yaw), tf.translation.y + s * std::sin(yaw)); c > best + 0.01) best = c, best_s = s;
  }
  if (here >= pol_.deliver.turn_clearance_m || std::abs(best_s) < 0.01) return;
  logger().info("MissionManager: [회전] 지도 벽까지 %.0f cm — 곧게 %+.0f cm 옮겨 %.0f cm 에서 돈다", here * 100, best_s * 100, best * 100);
  if (best_s < 0) {
    back_out(handle, generation, -best_s);
  } else {
    for (int k = 0; alive(handle, generation) && k < static_cast<int>(best_s / 0.006); ++k) {  // 0.06 m/s × 0.1 s
      if (const auto f = front(); f && f->x < pol_.deliver.bin_stop_m) break;
      base(0.06);
      sim_sleep(0.1);
    }
    base(0.0);
  }
}

std::vector<srf_engine::msgs::Point> MissionManagerNode::blocked_cells() {
  std::vector<srf_engine::msgs::Point> cells;
  const auto add = [&cells](const srf_engine::msgs::Transform& body_from, const srf_engine::msgs::Point& at) {
    if (const auto p = srf_engine::math::apply(body_from, at); std::hypot(p.x, p.y) < 0.6) cells.push_back(p);
  };
  const auto take = [&](const srf_engine::msgs::OccupancyGrid& grid, const srf_engine::msgs::Transform& body_from_grid, int from) {
    for (std::size_t i = 0; i < grid.data.size(); ++i)
      if (grid.data[i] >= from)
        add(body_from_grid, {grid.info.origin.position.x + (static_cast<double>(i % grid.info.width) + 0.5) * grid.info.resolution,
                             grid.info.origin.position.y + (static_cast<double>(i / grid.info.width) + 0.5) * grid.info.resolution, 0.0});
  };
  try {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto body_from_map = tf_buffer_.lookup_transform("base_link", "map").transform;
    // 벽 · 회수통은 local costmap 에 없다 (라이다만 보고, 뒤는 라이다가 못 본다) — 지도에서
    if (map_) take(*map_, body_from_map, 50);
    if (local_costmap_) take(*local_costmap_, tf_buffer_.lookup_transform("base_link", local_costmap_->header.frame_id).transform, 100);
    for (const auto& z : markers_.zones) {
      if (z.kind != "bin") continue;
      srf_engine::msgs::Transform map_from_zone;
      map_from_zone.translation = {z.pose.position.x, z.pose.position.y, 0.0};
      map_from_zone.rotation = z.pose.orientation;
      for (double u = -z.size.x / 2 + 0.025; u < z.size.x / 2; u += 0.05)
        for (double v = -z.size.y / 2 + 0.025; v < z.size.y / 2; v += 0.05) add(body_from_map, srf_engine::math::apply(map_from_zone, srf_engine::msgs::Point{u, v, 0.0}));
    }
  } catch (const std::exception&) {
    cells.clear();
  }
  return cells;
}

bool MissionManagerNode::would_touch(double dx, double dyaw) { return pol_.drive.check_body && touches_more(body(), blocked_cells(), dx, dyaw, 0.025); }

bool MissionManagerNode::make_room(Handle& handle, int generation, double reach) {
  if (!pol_.drive.check_body) return false;
  const double shift = room_shift(body(), blocked_cells(), reach, farthest(body()) + 0.03, 0.025);  // 충돌 감시의 회전 원 (rotation_clearance) 까지 비게
  if (shift == 0.0) return false;
  logger().info("MissionManager: [자리] 돌 자리가 없다 → 곧게 %+.0f cm", shift * 100);
  if (shift < 0.0) {
    back_out(handle, generation, -shift);
    return true;
  }
  for (int k = 0; alive(handle, generation) && k < static_cast<int>(shift / 0.006) && !would_touch(0.03, 0.0); ++k) {  // 0.06 m/s × 0.1 s
    base(0.06);
    sim_sleep(0.1);
  }
  base(0.0);
  return true;
}

void MissionManagerNode::back_out(Handle& handle, int generation, double meters) {
  for (int k = 0; alive(handle, generation) && k < static_cast<int>(meters / 0.006); ++k) {  // 0.06 m/s × 0.1 s
    if (would_touch(-0.03, 0.0)) {
      logger().info("MissionManager: [물러나기] %.0f cm 중 %.0f cm — 더 가면 몸이 벽 · 상자에 닿는다", meters * 100, k * 0.6);
      break;
    }
    double rear = 10.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (scan_ && scan_->angle_increment != 0.0) {
        for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
          const double a = scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
          const double r = scan_->ranges[i];
          // 몸 폭 통로의 뒤만 — ±40° 부채꼴은 회수통 칸 옆벽을 뒤로 보고 바로 섰다 (seed 7: 칸 안에 남아 돌다 벽에 1048 번).
          //   통로 |y| < 0.20: 몸 반폭 (바퀴) 0.153 + 여유 — 0.15 였을 때 비스듬한 벽 모서리가 통로 밖에 걸려 설 자리로 물러나다 wall27 에 닿았다 (seed 42)
          const double x = r * std::cos(a), y = r * std::sin(a);
          if (x < 0.0 && std::abs(y) < 0.20 && std::isfinite(r) && r > scan_->range_min) rear = std::min(rear, -x);
        }
      }
    }
    if (!pol_.drive.check_body && rear < 0.26) break;  // 몸 뒤 끝 0.197 + 여유
    base(-0.06);
    sim_sleep(0.1);
  }
  base(0.0);
}

bool MissionManagerNode::drive_to_bin(Handle& handle, int generation, const std::string& category, std::string& error, std::string* approach_out,
                                      std::optional<srf_engine::msgs::MapZone>* bin_out) {
  // 그 종류 회수통 approach 마커 (role=bin_approach, category) 로 셀 이동. 쥔 것은 주행 자세 · 그리퍼 닫힘 (carrying_ 은 부른 쪽이)
  std::optional<srf_engine::msgs::Pose2D> approach;
  std::string approach_name;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& m : markers_.markers) {
      if (prop(m, "role") == "bin_approach" && prop(m, "category") == category)
        approach = srf_engine::msgs::Pose2D{m.pose.position.x, m.pose.position.y, srf_engine::math::yaw_of(m.pose.orientation)}, approach_name = m.name;
    }
  }
  const auto bin = find_bin(category);
  if (approach_out) *approach_out = approach_name;
  if (bin_out) *bin_out = bin;
  if (!approach) {
    error = category + " 회수통 approach 마커가 없다 (미션-마커)";
    return false;
  }
  publish_status("running", "recycle", category + " 회수통 앞으로");
  // 집은 자리 앞이 붙어 있으면 (벽 · 상자) 돌 자리가 없다 → 25 cm 물러나서 간다
  if (const auto f = front(); f && f->x < pol_.drive.stop_x_m + 0.05) {
    logger().info("MissionManager: [넣기] 앞 %.2f m 가 막혔다 → 25 cm 물러나서 간다", f->x);
    if (!make_room(handle, generation, 0.25)) back_out(handle, generation, 0.25);
  }
  {  // 가는 동안은 주행 자세 (쥐고 있으면 그리퍼 닫힘 — arm_pose 가 carrying_ 을 본다)
    std::string why;
    if (!arm_pose(handle, generation, {}, "cruise", why)) logger().warn("MissionManager: [놓기] 주행 자세로 못 갔다: %s", why.c_str());
  }
  // 집었으면 그 종류 회수통 approach 좌표로 바로 cell 경로 (사용자 2026-12-09) — 칸 앞 빈 자리 · 직각 들어가기는 하지 않는다
  set_phase("bin 이동", approach_name);
  bin_stand_ = true;
  auto d = drive(handle, generation, {*approach}, false, error, nullptr, std::nullopt, approach->theta);  // 설 자리는 마커 방향이 1 순위
  bin_stand_ = false;
  if (d != Drive::Arrived) {
    if (error.empty()) error = category + " 회수통 앞으로 못 갔다";
    return false;
  }
  if (last_entry_)  // 나갈 때 (다음 이동) 이 진입점을 먼저 지난다 — 방향은 회수통을 본 그대로 (후진으로 빠져나온다)
    exit_via_ = srf_engine::msgs::Pose2D{last_entry_->x, last_entry_->y, std::atan2(approach->y - last_entry_->y, approach->x - last_entry_->x)};
  // 설 자리는 approach 점을 바라본다 (stand_point) — 앞면까지 곧게 붙는 다음 단계를 위해 회수통 가운데를 바라보게 돈다
  //   (approach 점만 보고 서서 회수통 앞면을 라이다 · 지도 모두 못 찾았다, 사용자 2026-12-15)
  if (bin) try {
      const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
      bin_turn_at_ = srf_engine::msgs::Point{t.translation.x, t.translation.y, 0.0};  // 나갈 때 여기까지 곧게 물러나 돈다 (돌 자리가 있는 곳)
      const double want = std::atan2(bin->pose.position.y - t.translation.y, bin->pose.position.x - t.translation.x);
      if (const double left = std::remainder(want - srf_engine::math::yaw_of(t.rotation), 2 * kPi); std::abs(left) > 0.05) {
        logger().info("MissionManager: [넣기] %s 회수통 가운데를 바라보게 %.0f° 돈다", category.c_str(), left * 180 / kPi);
        room_to_turn(handle, generation);
        if (!turn(handle, generation, left, 0.5) && !alive(handle, generation)) return false;
      }
    } catch (const std::exception&) {
    }
  return true;
}

std::optional<srf_engine::msgs::MapZone> MissionManagerNode::find_bin(const std::string& category) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::optional<srf_engine::msgs::MapZone> bin;  // 회수통 자리는 마커 (zone kind=bin) 가 안다 — 놓을 자리도 거기서
  for (const auto& z : markers_.zones)
    if (z.kind == "bin" && prop(z, "category") == category && z.size.z > 0.0) bin = z;
  return bin;
}

std::optional<srf_engine::msgs::Point> MissionManagerNode::bin_front(const std::optional<srf_engine::msgs::MapZone>& bin) {
  // 앞면까지 거리 (몸 기준 x): 라이다 앞 점. 쥔 물체 (서 있는 페트 18 cm) 가 라이다 높이 (13 cm) 를 정면에서 가리면 앞 점이 안 나와
  //   "앞면을 라이다로 못 찾았다" 로 4 번 실패했다 (seed 42, 2026-12-13) → 그때는 지도의 회수통 구역 (bin zone) 과 TF 로 앞면을 계산한다
  if (const auto f = front(); f && f->x > 0.10) return f;  // 0.10 안은 쥔 물체 자신
  if (!bin) return std::nullopt;
  try {
    const auto b = srf_engine::math::apply(srf_engine::math::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), bin->pose.position);
    return srf_engine::msgs::Point{b.x - bin->size.x / 2.0, b.y, 0.0};  // 통 가운데 − 반 길이 = 앞면 (몸 앞으로 들어간다)
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::optional<srf_engine::msgs::Point> MissionManagerNode::close_to_bin(Handle& handle, int generation, const std::string& category,
                                                                      const std::optional<srf_engine::msgs::MapZone>& bin, std::string& error) {
  // 통 앞면이 pol_.deliver.bin_stop_m 이 될 때까지 붙는다 (회수통은 치울 물체가 아니다 — 라이다 앞 점 그대로). 앞면 (몸 기준) 을 낸다
  const auto gap = [&] { return bin_front(bin); };

  for (int k = 0; k < 100 && alive(handle, generation); ++k) {
    const auto f = gap();
    if (!f || f->x <= pol_.deliver.bin_stop_m) break;
    base(0.03);
    sim_sleep(0.1);
  }
  base(0.0);
  if (!alive(handle, generation)) {
    error = "중지";
    return std::nullopt;
  }
  const auto f = gap();
  if (!f || f->x > pol_.deliver.bin_stop_m + 0.08) {
    error = category + " 회수통 앞면을 못 찾았다 (라이다 · 지도 모두)";
    return std::nullopt;
  }
  return f;
}

bool MissionManagerNode::toss_in_bin(Handle& handle, int generation, const std::string& category, const std::optional<srf_engine::msgs::MapZone>& bin,
                                     std::string& error, bool& tried) {
  const auto& d = pol_.deliver;
  tried = false;
  {
    std::string why;
    if (const auto held = holding(why); held && !*held) {
      error = "던지기 전에 보니 쥔 것이 없다 (" + why + ")";
      clear_deck(handle, generation);
      return false;
    }
  }
  if (d.toss_windup.size() < 3) {
    error = "deliver.toss_windup 은 [joint2, joint3, joint4]";
    return false;
  }
  if (!bin) {
    error = "던질 회수통 마커가 없다";
    return false;
  }
  // 휘두른 끝: 통 가운데 위 (통 높이 + over_margin) — 놓기와 같은 자리. approach 에서 팔이 안 닿으면 몸 쪽으로 2 cm 씩 당기되 통 앞 턱 안쪽까지만
  double floor_z = 0.0;
  srf_engine::msgs::Point over;
  const auto measure = [&] {
    try {
      floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
      over = srf_engine::math::apply(tf_buffer_.lookup_transform("base_link", "map").transform, bin->pose.position);
      return true;
    } catch (const std::exception& e) {
      error = std::string("통 자리를 몸 기준으로 못 바꿨다: ") + e.what();
      return false;
    }
  };
  if (!measure()) return false;
  // 휘두르는 궤적은 고정이라 쥔 것이 몸 앞 0.35~0.45 m 에 떨어진다 — 통 가운데가 그 거리에 오게 곧게 다가가거나 물러난다
  //   (nav 가 설 자리 20 cm 앞에서 서 통 가운데 몸 앞 0.54 m 에서 던져 통 앞 턱에 떨어졌다, 시험 2026-12-17)
  // 날아가는 거리는 몸 앞 0.25 (종이 · 페트) ~ 0.42 m (캔) 로 흩어진다 — 짧으면 통 앞 턱에 맞고 밖으로, 길면 통 뒤 벽에 맞고 안으로 (시험 2026-12-17):
  //   통 (깊이 19 cm) 가운데를 deliver.toss_center_m (0.30 m — 놓기와 같은 통 앞 0.17 m) 에 둬 짧은 쪽도 통 안에 떨어지게
  const double kTossCenterM = pol_.deliver.toss_center_m;
  if (const double gap = over.x - kTossCenterM; std::abs(gap) > 0.04 && std::abs(over.y) < 0.15) {
    logger().info("MissionManager: [던지기] 통 가운데 몸 앞 %.2f m → %.2f m 가 되게 곧게 %s", over.x, kTossCenterM, gap > 0 ? "다가간다" : "물러난다");
    if (gap < 0) {
      back_out(handle, generation, -gap);
    } else {
      for (int k = 0; alive(handle, generation) && k < static_cast<int>(gap / 0.006); ++k) {  // 0.06 m/s × 0.1 s
        if (const auto f = front(); f && f->x < d.bin_stop_m) break;  // 앞은 통이다 — 주행 정지 거리 (0.33) 가 아니라 통 앞에 붙는 거리까지
        base(0.06);
        sim_sleep(0.1);
      }
      base(0.0);
    }
    if (!measure()) return false;
  }
  over.z = floor_z + bin->size.z + d.over_margin_m;
  const double center_x = over.x, lip_x = center_x - bin->size.x / 2.0 + d.over_margin_m;  // 몸 쪽 턱 안쪽 (통이 몸을 본다)
  if (center_x - lip_x < 0.0 || lip_x < 0.10) {
    error = "통 자리가 이상하다 (가운데 몸 앞 " + std::to_string(center_x).substr(0, 4) + " m)";
    return false;
  }
  publish_status("running", "recycle", category + " 회수통에 던져 넣는다");
  const double pan = std::atan2(over.y, over.x + kArmYawX);  // 어깨 (joint1) 를 놓을 자리로
  // 놓은 뒤 통 앞에 새로 생긴 형태 마커가 있으면 밖에 떨어진 것 (통 안은 거르기 "회수통 둘레" 로 마커가 안 생긴다)
  const auto shapes_near_bin = [&] {
    std::set<std::string> names;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& m : markers_.markers)
      if (m.name.rfind("shape_", 0) == 0 && std::hypot(m.pose.position.x - bin->pose.position.x, m.pose.position.y - bin->pose.position.y) < 0.9) names.insert(m.name);
    return names;
  };
  const auto before = shapes_near_bin();
  srf_manipulation::MoveGroupGoal windup;  // 젖히기: 쥔 채 (carrying_ — 닫힘 · 느리게)
  windup.joint_goal = {pan, d.toss_windup[0], d.toss_windup[1], d.toss_windup[2]};
  windup.grip = pol_.pick.grip_closed;
  windup.speed = pol_.pick.arm_fast;
  windup.cartesian = false;
  if (!arm(handle, generation, windup, error)) return false;
  {  // 휘두르기: 쥔 채 (그리퍼 닫힘 명령 그대로) 통 위까지 빠르게 — 들고 가는 중의 느린 속도 제한만 이 한 번 푼다.
    //   닿는지는 실제 IK 로 (기구학 손목 후보는 닿는다는데 MoveIt 은 "링크 길이 밖" 으로 거절해 세 번 빠져나왔다 갔다 — 사용자 "던질려다가 뒤로가는건 뭔데"):
    //   안 되면 2 cm 씩 몸 쪽으로 통 턱 안쪽까지, 끝내 안 닿으면 팔을 주행 자세로 되돌리고 다가가 놓는다 (tried = false)
    carrying_ = false;
    struct Restore {
      std::atomic<bool>& flag;
      ~Restore() { flag = true; }
    } restore{carrying_};
    // 도중에 그리퍼만 연다: MoveIt (joint_trajectory_controller → arm_joint_command_moveit, mux 10) 이 내는 팔 명령을 받아 두었다가
    //   toss_release_s 뒤부터 그 팔 값 그대로 + 그리퍼 열림으로 arm_joint_command_mission (mux 50) 에 낸다 — 팔은 궤적대로, 손만 놓는다
    //   받는 칸은 힙에 (값으로 잡는다) · 끝나면 구독을 끊는다: Subscription 은 소멸해도 끊기지 않아, 스택을 참조로 잡은 콜백이 이 함수가 끝난 뒤에도
    //   MoveIt 명령마다 죽은 스택에 썼다 → "소유자가 죽었습니다" 뒤 미션 줄이 멈춰 joint_states · 형태 · YOLO 를 못 받았다 (시험 2026-12-17)
    struct Latest {
      std::mutex mutex;
      std::optional<srf_engine::msgs::JointState> command;
      std::optional<double> first_at;  // 휘두르기가 젖힌 자세를 벗어난 첫 명령 시각 — 놓는 때를 여기서 잰다
      double from_j2 = std::numeric_limits<double>::quiet_NaN();  // 젖힌 자세 joint2 (휘두르기 전엔 NaN — 젖히기 명령은 안 센다)
    };
    const auto latest = std::make_shared<Latest>();
    auto command_sub = subscribe<srf_engine::msgs::JointState>("arm_joint_command_moveit", [this, latest](const srf_engine::msgs::JointState& m) {
      std::lock_guard<std::mutex> lock(latest->mutex);
      latest->command = m;
      // 늦게 온 젖히기 명령으로 재기 시작하면 일찍 놓아 몸 뒤 위에서 떨어뜨렸다 (시험 2026-12-17) — joint2 가 젖힌 자세에서 0.05 rad 움직인 때부터
      if (!latest->first_at && std::isfinite(latest->from_j2))
        for (std::size_t i = 0; i < m.name.size() && i < m.position.size(); ++i)
          if (m.name[i] == "joint2" && std::abs(m.position[i] - latest->from_j2) > 0.05) latest->first_at = now();
    }, srf_engine::QOS_COMMAND);
    struct Unsubscribe {
      srf_engine::Subscription<srf_engine::msgs::JointState>& sub;
      ~Unsubscribe() { sub.cancel(); }
    } unsubscribe{command_sub};
    bool released = false;
    double started = now();
    const auto open_midway = [&]() -> bool {
      // 궤적이 움직이기 시작한 때부터 잰다: 요청 때부터 재면 계획 시간만큼 일찍 놓아 젖힌 자세 (몸 뒤 위) 에서 떨어뜨렸다 (시험 2026-12-17)
      std::optional<srf_engine::msgs::JointState> c;
      {
        std::lock_guard<std::mutex> lock(latest->mutex);
        if (!latest->first_at) return false;
        c = latest->command;
      }
      // 놓는 때는 실제 joint2 로: 같은 시각이라도 팔이 따라온 만큼이 달라 joint2 -0.89 에서 놓으면 몸 뒤 위에서 떨어지고 -0.79 ~ -0.73 이면 통에 들어갔다 (시험 2026-12-17).
      //   젖힌 자세에서 0.24 rad 지나면 놓는다 — 못 지나도 toss_release_s + 0.3 s 에는 놓는다
      {
        std::optional<std::array<double, 5>> q;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          q = joints_;
        }
        const bool passed = q && (*q)[1] >= d.toss_windup[0] + d.toss_release_rise_rad;
        std::lock_guard<std::mutex> lock(latest->mutex);
        if (!passed && now() - *latest->first_at < d.toss_release_s + 0.3) return false;
      }
      if (!c) return false;
      bool has_grip = false;
      for (std::size_t i = 0; i < c->name.size() && i < c->position.size(); ++i)
        if (c->name[i] == "gripper_left_joint") c->position[i] = pol_.pick.grip_open, has_grip = true;
      if (!has_grip) c->name.push_back("gripper_left_joint"), c->position.push_back(pol_.pick.grip_open);
      publish<srf_engine::msgs::JointState>("arm_joint_command_mission", *c);
      if (!released) {
        std::optional<std::array<double, 5>> q;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          q = joints_;
        }
        logger().info("MissionManager: [던지기] 휘두르는 중 %.2f s 에 그리퍼를 연다 (joint2 %.2f · joint3 %.2f rad)", now() - started, q ? (*q)[1] : NAN, q ? (*q)[2] : NAN);
      }
      released = true;
      head_held_ = true;  // 다음 MoveIt 전에 mux 가 미션 입력을 놓을 때까지 기다리게
      return false;  // 멈추지 않는다 — 궤적은 끝까지
    };
    // 휘두르는 동안만 moveit_planner 관절 속도 · 가속 한계를 올린다 (매개변수 서비스 — 바로 반영된다), 끝나면 되돌린다
    namespace rcl = srf_engine::msgs::rcl_interfaces;
    const auto planner_limits = [&](double speed, double accel) {
      rcl::SetParametersRequest request;
      for (const auto& [name, value] : {std::pair{"max_joint_speed", speed}, std::pair{"max_joint_accel", accel}}) {
        rcl::Parameter p;
        p.name = name;
        p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::Double);
        p.value.double_value = value;
        request.parameters.push_back(p);
      }
      try {
        (void)call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>("moveit_planner/set_parameters_atomically", request);
      } catch (const std::exception& e) {
        logger().warn("MissionManager: [던지기] moveit_planner 속도 한계를 못 바꿨다: %s", e.what());
      }
    };
    double old_speed = 0.35, old_accel = 1.0;
    try {
      rcl::GetParametersRequest get;
      get.names = {"max_joint_speed", "max_joint_accel"};
      const auto got = call_service<rcl::GetParametersRequest, rcl::GetParametersResponse>("moveit_planner/get_parameters", get);
      if (got.values.size() == 2) old_speed = got.values[0].double_value, old_accel = got.values[1].double_value;
    } catch (const std::exception&) {
    }
    planner_limits(d.toss_max_joint_speed, d.toss_max_joint_accel);
    struct Limits {
      std::function<void()> undo;
      ~Limits() { undo(); }
    } limits{[&] { planner_limits(old_speed, old_accel); }};
    bool swung = false;
    if (d.toss_swing.size() >= 3) {  // 관절 자세로 휘두른다 — 늘 닿는다. 통 위까지 안 닿아도 도중에 놓아 날린다
      srf_manipulation::MoveGroupGoal goal;
      goal.joint_goal = {pan, d.toss_swing[0], d.toss_swing[1], d.toss_swing[2]};
      goal.grip = pol_.pick.grip_closed;
      goal.speed = d.toss_speed;
      goal.cartesian = false;
      started = now();
      {
        std::lock_guard<std::mutex> lock(latest->mutex);
        latest->command.reset(), latest->first_at.reset(), latest->from_j2 = d.toss_windup[0];  // 젖히기 명령은 빼고 휘두르기부터
      }
      swung = arm(handle, generation, goal, error, open_midway) || released;
    }
    if (!swung) {
      logger().info("MissionManager: [던지기] approach 에서 팔이 통 위 (가운데 몸 앞 %.2f m · 턱 안쪽 %.2f m) 에 안 닿는다 — 다가가 놓는다", center_x, lip_x);
      srf_manipulation::MoveGroupGoal cruise;
      cruise.joint_goal = {pose("cruise")[0], pose("cruise")[1], pose("cruise")[2], pose("cruise")[3]};
      cruise.grip = pol_.pick.grip_closed;
      cruise.speed = pol_.pick.arm_sweep * 0.5;
      cruise.cartesian = false;
      std::string ignore;
      (void)arm(handle, generation, cruise, ignore);
      error.clear();
      return false;  // tried = false
    }
    tried = true;
  }
  logger().info("MissionManager: [던지기] %s 를 %s 위 (몸 앞 %.2f, %.2f, 높이 %.2f) 로 휘둘렀다", category.c_str(), bin->name.c_str(), over.x, over.y, over.z);
  if (!release(handle, generation, error)) return false;  // 그 자리에서 연다 → 주행 자세로 (통 앞 바닥을 내려다본다)
  error.clear();
  sim_sleep(d.toss_check_s);
  for (const auto& name : shapes_near_bin())
    if (!before.count(name)) {
      error = "던졌는데 통 밖에 떨어졌다 (" + name + ")";
      logger().info("MissionManager: [던지기] %s", error.c_str());
      return false;
    }
  logger().info("MissionManager: [던지기] 통 앞에 새 형태 마커가 없다 → 들어갔다");
  return true;
}

bool MissionManagerNode::put_in_bin(Handle& handle, int generation, const std::string& category, const std::optional<srf_engine::msgs::MapZone>& bin,
                                    const srf_engine::msgs::Point& front_at, std::string& error) {
  // 통 위로 (앞 턱 6 cm 안쪽, 통 높이 + 6 cm) → 놓는다 → 팔을 든다 → 조금 물러난다. front_at: 통 앞면 (몸 기준)
  const auto* f = &front_at;
  const double bin_height = bin ? bin->size.z : pol_.deliver.default_bin_height_m;
  double floor_z = 0.0;
  try {
    floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  {
    std::string why;
    if (const auto held = holding(why); held && !*held) {
      error = "넣기 전에 보니 쥔 것이 없다 (" + why + ")";
      clear_deck(handle, generation);  // 상판에 떨어졌으면 바닥으로
      return false;
    }
  }
  publish_status("running", "recycle", category + " 회수통에 넣는다");
  srf_engine::msgs::Point over{f->x + pol_.deliver.over_margin_m, 0.0, floor_z + bin_height + pol_.deliver.over_margin_m};
  if (bin) {  // 마커의 통 가운데를 몸 기준으로 (라이다 앞면은 확인만)
    try {
      const auto t = tf_buffer_.lookup_transform("base_link", "map").transform;
      const double yaw = srf_engine::math::yaw_of(t.rotation);
      const double mx = bin->pose.position.x, my = bin->pose.position.y;
      over.x = t.translation.x + std::cos(yaw) * mx - std::sin(yaw) * my;
      over.y = t.translation.y + std::sin(yaw) * mx + std::cos(yaw) * my;
      logger().info("MissionManager: [넣기] %s 통 가운데 (마커) = 몸 앞 (%.3f, %.3f), 라이다 앞면 %.3f", bin->name.c_str(), over.x, over.y, f->x);
    } catch (const std::exception& e) {
      logger().warn("MissionManager: [넣기] 통 마커를 몸 기준으로 못 바꿨다 (%s) — 라이다 앞면으로", e.what());
    }
  }
  // 종이는 끝을 쥐고 매달려 서서 떨어져 몸 쪽으로 넘어진다 — 통 가운데에 놓으면 넘어진 끝이 앞 턱 (가운데 -9.5 cm) 밖으로 나갔다 (시험 2026-12-17: 24 번 중 2 번) → deliver.paper_inset_m 안쪽
  if (bin && category == "paper") over.x += pol_.deliver.paper_inset_m;
  if (!fit_reach(handle, generation, over, {over.z}, error)) return false;
  if (!arm_to(handle, generation, over, -1.0, pol_.pick.arm_sweep, error)) return false;
  std::optional<srf_engine::msgs::Point> dropped_at;
  try {
    const auto t = tf_buffer_.lookup_transform("map", "end_effector_link").transform.translation;
    dropped_at = srf_engine::msgs::Point{t.x, t.y, t.z};
  } catch (const std::exception&) {
  }
  if (!release(handle, generation, error)) return false;
  if (bin && dropped_at) {  // 놓은 손끝이 통 마커 상자 안이었나 (아니면 바닥에 떨군 것 — 그 종류는 계속 찾는다)
    const double yaw = srf_engine::math::yaw_of(bin->pose.orientation);
    const double dx = dropped_at->x - bin->pose.position.x, dy = dropped_at->y - bin->pose.position.y;
    const double u = std::cos(yaw) * dx + std::sin(yaw) * dy, v = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    const bool inside = std::abs(u) <= bin->size.x / 2.0 + pol_.deliver.inside_margin_m && std::abs(v) <= bin->size.y / 2.0 + pol_.deliver.inside_margin_m;
    logger().info("MissionManager: [넣기] 놓은 손끝 map (%.3f, %.3f, %.3f) — %s 가운데에서 (%.3f, %.3f) → %s", dropped_at->x, dropped_at->y,
                  dropped_at->z, bin->name.c_str(), u, v, inside ? "통 안" : "통 밖");
    if (!inside) {
      back_out(handle, generation, pol_.deliver.backoff_m);
      error = "통 밖에 놓았다 (" + bin->name + " 가운데에서 " + std::to_string(u).substr(0, 5) + ", " + std::to_string(v).substr(0, 5) + ")";
      return false;
    }
  }
  back_out(handle, generation, pol_.deliver.backoff_m);
  return true;
}

bool MissionManagerNode::deliver(Handle& handle, int generation, const std::string& category, std::string& error) {
  const Carrying carrying(*this);
  // 1) 그 종류 회수통 approach 로 (drive_to_bin)
  std::string approach_name;
  std::optional<srf_engine::msgs::MapZone> bin;
  if (!drive_to_bin(handle, generation, category, error, &approach_name, &bin)) return false;
  // 1') 확률로 그 자리에서 던져 넣는다 (approach 는 통 바로 앞 — 다가가 놓기 · 물러나기를 건너뛴다)
  //   종이 (가볍고 납작) 는 deliver.toss_paper 일 때만: 0.19 ~ 0.28 m 밖에 안 날아가 통 앞 턱 (가장 붙어도 몸 앞 0.215 m) 에 걸렸다 — 던지기 캔 13/13 · 페트 9/10 · 종이 7/10 (시험 2026-12-17)
  if ((category != "paper" || pol_.deliver.toss_paper) && std::uniform_real_distribution<double>(0.0, 1.0)(rng_) < pol_.deliver.toss_ratio) {
    holding_base_ = true;
    struct Release {
      std::atomic<bool>& flag;
      ~Release() { flag = false; }
    } hold{holding_base_};
    set_phase("던지기", approach_name);
    bool tried = false;
    const bool ok = toss_in_bin(handle, generation, category, bin, error, tried);
    if (tried) return ok;
    error.clear();  // 못 던졌다 (안 닿는다) — 다가가 놓는다
  }
  // 2) 통 앞면까지 붙는다 (close_to_bin) — 놓는 동안도 몸을 잡아 둔다
  holding_base_ = true;
  struct Release {
    std::atomic<bool>& flag;
    ~Release() { flag = false; }
  } hold{holding_base_};
  set_phase("bin 접근", approach_name);
  const auto f = close_to_bin(handle, generation, category, bin, error);
  if (!f) return false;
  logger().info("MissionManager: [넣기] 통 앞면 %.2f m (%s)", f->x, front() && front()->x > 0.10 ? "라이다" : "지도 · TF — 쥔 것이 라이다를 가렸다");
  // 3) 통 위로 놓는다 (put_in_bin)
  set_phase("place", approach_name);
  return put_in_bin(handle, generation, category, bin, *f, error);
}

bool MissionManagerNode::release(Handle& handle, int generation, std::string& error) {
  std::optional<std::array<double, 5>> q;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    q = joints_;
    held_category_.clear();  // 놓는다 — 잡기 확인 · 넣기가 보는 종류도 비운다
  }
  srf_manipulation::MoveGroupGoal open;
  if (q) open.joint_goal = {(*q)[0], (*q)[1], (*q)[2], (*q)[3]};
  else open.preset = "cruise";
  open.grip = pol_.pick.grip_open;
  open.speed = pol_.pick.arm_fast;
  open.cartesian = false;
  if (!arm(handle, generation, open, error)) return false;
  srf_manipulation::MoveGroupGoal up;
  up.joint_goal = {pose("cruise")[0], pose("cruise")[1], pose("cruise")[2], pose("cruise")[3]};
  up.grip = pol_.pick.grip_open;
  up.speed = pol_.pick.arm_fast;
  up.cartesian = false;
  return arm(handle, generation, up, error);
}

std::optional<srf_engine::msgs::Point> MissionManagerNode::front() {
  std::optional<srf_engine::msgs::LaserScan> scan;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    scan = scan_;
  }
  if (!scan) return std::nullopt;
  try {
    return front_point(*scan, tf_buffer_.lookup_transform("base_link", scan->header.frame_id).transform, pol_.drive.corridor_halfwidth_m);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::optional<srf_engine::msgs::Point> MissionManagerNode::blocker(double stop_x) {
  const auto f = front();
  if (!f || f->x > stop_x || inside_footprint(body(), f->x, f->y)) return std::nullopt;  // 몸 안의 점은 쥔 물건이다
  try {
    const auto at = srf_engine::math::apply(tf_buffer_.lookup_transform("map", "base_link").transform, *f);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!map_ || on_static(at.x, at.y)) return std::nullopt;
    return srf_engine::msgs::Point{at.x, at.y, 0.0};
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

bool MissionManagerNode::fit_reach(Handle& handle, int generation, srf_engine::msgs::Point& tcp, const std::vector<double>& heights, std::string& error) {
  double floor_z = 0.0;
  try {
    floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  const auto reaches = [&](double x) {
    for (const double h : heights) {
      bool any = false;
      for (double pitch = -60.0; pitch <= 90.0 && !any; pitch += 5.0) any = arm_reaches({x, tcp.y, h}, pitch * kPi / 180.0, floor_z);
      if (!any) return false;
    }
    return true;
  };
  double shift = 0.0;  // 로봇이 앞으로 갈 거리 (+) — 손끝은 그만큼 가까워진다
  bool found = false;
  for (int k = 0; k <= 15 && !found; ++k) {
    for (const double s : {0.01 * k, -0.01 * k}) {
      if (reaches(tcp.x - s)) {
        shift = s, found = true;
        break;
      }
    }
  }
  if (!found) {
    error = "팔이 (" + std::to_string(tcp.x).substr(0, 5) + ", " + std::to_string(tcp.y).substr(0, 5) + ") 둘레 어디에도 닿지 않는다 (앞뒤 15 cm 를 봤다)";
    return false;
  }
  if (std::abs(shift) < 0.005) return true;
  // 닿는 자리로 몸을 옮긴다 (cmd_vel_recycle 3 cm/s) — 옮긴 뒤 손끝 자리는 map 으로 다시 잰다
  logger().info("MissionManager: 팔이 안 닿는다 (IK) → 몸을 %s 으로 %.0f cm 옮긴다", shift > 0.0 ? "앞" : "뒤", std::abs(shift) * 100.0);
  srf_engine::msgs::Point in_map;
  try {
    in_map = srf_engine::math::apply(tf_buffer_.lookup_transform("map", "base_link").transform, tcp);
  } catch (const std::exception& e) {
    error = std::string("로봇 위치가 없다: ") + e.what();
    return false;
  }
  holding_base_ = true;
  struct Release {
    std::atomic<bool>& flag;
    ~Release() { flag = false; }
  } hold{holding_base_};
  for (int k = 0; k < static_cast<int>(std::ceil(std::abs(shift) / 0.003)) && alive(handle, generation); ++k) {  // 0.03 m/s × 0.1 s
    base(shift > 0.0 ? 0.03 : -0.03);
    sim_sleep(0.1);
  }
  base(0.0);
  if (!alive(handle, generation)) {
    error = "중지";
    return false;
  }
  try {
    const double z = tcp.z;
    tcp = srf_engine::math::apply(srf_engine::math::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), in_map);
    tcp.z = z;
  } catch (const std::exception&) {
    tcp.x -= shift;
  }
  return true;
}

bool MissionManagerNode::arm(Handle& handle, int generation, srf_manipulation::MoveGroupGoal goal, std::string& error, const std::function<bool()>& stop) {
  // 관절 목표는 한계 안으로 (재 둔 관절 값이 한계를 조금 넘으면 MoveIt 이 거부했다 — 집기 닫기)
  for (std::size_t i = 0; i < goal.joint_goal.size() && i < 4; ++i) goal.joint_goal[i] = std::clamp(goal.joint_goal[i], kArmLower[i] + 1e-4, kArmUpper[i] - 1e-4);
  // 들고 가는 중 (carrying_) 의 팔 동작은 그리퍼를 닫힘으로 고정하고 느리게: 그리퍼 목표 없음 (-1) 이면 풀려 쥔 캔이 빠졌다 (넣으러 가다 쳐내기, 사용자 2026-12-13)
  if (carrying_) {
    if (goal.grip < -0.5) goal.grip = pol_.pick.grip_closed;
    goal.speed = std::min(goal.speed, pol_.pick.arm_sweep * 0.5);
  }
  {  // 접힌 주행 자세에서 펼 때는 손목 (joint4) 부터 든다 — 한꺼번에 펴면 joint4 가 끼어 털컥 · 과부하 (err 32) 로 섰다 (사용자 2026-12-14)
    std::optional<std::array<double, 5>> q;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      q = joints_;
    }
    const bool to_folded = goal.joint_goal.size() >= 2 && goal.joint_goal[1] < -1.7;
    if (q && (*q)[1] < -1.7 && !to_folded && (*q)[3] > pol_.pick.unfold_wrist_rad + 0.1) {
      srf_manipulation::MoveGroupGoal lift;
      lift.joint_goal = {(*q)[0], (*q)[1], (*q)[2], pol_.pick.unfold_wrist_rad};
      lift.grip = -1.0;
      lift.speed = std::min(goal.speed, pol_.pick.arm_sweep);
      if (!arm(handle, generation, lift, error, stop)) return false;  // 다시 부르면 joint4 가 들려 있어 여기 안 온다
    }
  }
  ++arm_moving_;  // 주행 트래킹이 비켜 준다 (skills/drive_track.cpp)
  struct Done {
    std::atomic<int>& n;
    ~Done() { --n; }
  } done{arm_moving_};
  // 주행 트래킹이 arm_servo (mux 40) 로 쥐고 있었으면 풀릴 때까지 (arm_servo input_timeout 0.5 + mux timeout 0.5) — MoveIt (10) 첫 부분이 묻혀 튀지 않게
  while (now() - drive_track_sent_.load() < 1.1 && alive(handle, generation)) sim_sleep(0.05);
  if (head_held_) {  // 주행 중 미션이 쥔 고개를 mux 가 MoveIt 에 넘기게 (timeout 0.5) — 아니면 궤적 첫 0.5 s 가 묻히고 튄다
    sim_sleep(pol_.lockon.release_wait_s);
    head_held_ = false;
  }
  if (!alive(handle, generation)) {  // 멈춘 뒤 (팔 멈추기 · E-STOP · 중지) 에는 보내지 않는다 — 보냈다 취소하면 그 사이 움직인다
    error = "중지";
    return false;
  }
  std::shared_ptr<srf_engine::ClientGoalHandle<srf_manipulation::MoveGroupGoal, srf_manipulation::MoveGroupFeedback, srf_manipulation::MoveGroupResult>> h;
  try {
    h = move_->send_goal(goal);
  } catch (const std::exception& e) {
    error = std::string("팔 (move_action) 없음: ") + e.what();
    return false;
  }
  srf_engine::ActionResult result{srf_engine::GoalStatus::Accepted, {}};
  while ((result = h->result(0.05)).status == srf_engine::GoalStatus::Accepted) {
    if (holding_base_) base(0.0);  // 팔이 움직이는 동안 바닥을 쥐고 있는다 (mux 가 Nav2 로 넘기지 않게 — timeout 0.5 s)
    if (!alive(handle, generation)) {
      (void)h->cancel();
      error = "중지";
      return false;
    }
    if (stop && stop()) {  // 부른 쪽이 멈추라 했다 (스캔 중 대상 마커가 찍혔다)
      (void)h->cancel();
      error = "멈춤";
      return false;
    }
  }
  const auto* r = std::any_cast<srf_manipulation::MoveGroupResult>(&result.result);
  if (result.status == srf_engine::GoalStatus::Succeeded && r && r->error_code == srf_manipulation::MoveGroupResult::NONE) return true;
  error = "팔: " + (r && !r->error_msg.empty() ? r->error_msg : std::string("MoveIt 실패"));
  return false;
}

bool MissionManagerNode::arm_to(Handle& handle, int generation, const srf_engine::msgs::Point& tcp, double grip, double speed, std::string& error, double prefer) {
  double footprint_z = 0.0;
  try {
    footprint_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  const auto order = wrist_order(tcp, prefer, footprint_z);  // 기구학으로 닿는 손목 각을 prefer 에 가까운 차례로 4 개까지 (grasp.hpp)
  const double yaw = std::atan2(tcp.y, tcp.x + kArmYawX);
  for (const double pitch : order) {
    srf_manipulation::MoveGroupGoal goal;
    goal.target_pose.header.frame_id = "base_link";
    goal.target_pose.pose.position = tcp;
    goal.target_pose.pose.orientation = srf_engine::math::from_rpy(0.0, pitch * kPi / 180.0, yaw);
    goal.cartesian = false;
    goal.grip = grip;
    goal.speed = speed;
    if (arm(handle, generation, goal, error)) return true;
    if (!alive(handle, generation)) return false;
  }
  char at[64];
  std::snprintf(at, sizeof(at), "(%.2f, %.2f, %.2f)", tcp.x, tcp.y, tcp.z);
  error = std::string("팔이 ") + at + " 에 못 간다: " + error;
  return false;
}

double MissionManagerNode::turn_room(double* angle_out) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!scan_ || scan_->angle_increment == 0.0) return 10.0;
  double best = 10.0;
  for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
    const double angle = std::atan2(std::sin(scan_->angle_min + static_cast<double>(i) * scan_->angle_increment),
                                    std::cos(scan_->angle_min + static_cast<double>(i) * scan_->angle_increment));
    const double r = scan_->ranges[i];
    if (std::abs(angle) > 0.7 && std::isfinite(r) && r > scan_->range_min && r < best) {  // 앞 (±40°, 집을 물체) 은 뺀다
      best = r;
      if (angle_out) *angle_out = angle;
    }
  }
  return best;
}

void MissionManagerNode::sim_sleep(double seconds) {
  const double until = now() + seconds;  // 로봇 시간 (시뮬레이터 30배속이면 벽시계로는 1/30)
  while (now() < until && !closing_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
}

void MissionManagerNode::base(double vx, double wz) {
  srf_engine::msgs::Twist twist;
  twist.linear.x = vx;
  twist.angular.z = wz;
  publish<srf_engine::msgs::Twist>("cmd_vel_recycle", twist, srf_engine::QOS_COMMAND);
}

void MissionManagerNode::set_watch(bool on) {
  if (!on && skills_.running("drive_track")) return;  // 주행 트래킹이 켜 둔 것은 끄지 않는다
  if (!on && skills_.running("recycle") && !recycle_ending_) return;  // 분리수거가 처음부터 켜 둔 것도 (단계 스킬이 끝나며 끄지 않게, 사용자 2026-12-14)
  try {
    (void)call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("object_detector/set_watch", srf_engine::msgs::SetBoolRequest{on});
  } catch (const std::exception& e) {
    logger().warn("MissionManager: 검출 %s 실패: %s", on ? "켜기" : "끄기", e.what());  // 카메라 없는 실행 (enable_camera=false)
  }
}

bool MissionManagerNode::wall_between(const srf_engine::msgs::Point& at) {
  srf_engine::msgs::Point from;
  try {
    const auto p = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
    from = {p.x, p.y, 0.0};
  } catch (const std::exception&) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!map_) return false;
  // 몸 가운데 → 물체 직선을 2 cm 마다: 정적 지도에서 바닥이 아닌 칸 (벽 · 회수통) 이 하나라도 있으면 벽. 물체 쪽 끝 5 cm 는 뺀다 (벽에 붙은 물체)
  const double d = std::hypot(at.x - from.x, at.y - from.y);
  for (double s = 0.0; s < d - 0.05; s += 0.02) {
    const double x = from.x + (at.x - from.x) * s / d, y = from.y + (at.y - from.y) * s / d;
    if (!map_cells::on_floor(*map_, x, y)) return true;
  }
  return false;
}

double MissionManagerNode::update_interest() {
  // 화면 (D435 color 가로 69° · 세로 42°) 을 5x4 광선으로 나눠 바닥 (map z 0) 과 만나는 칸 = 지금 본 칸 (2.5 m 안)
  constexpr double kHalfH = 69.4 / 2.0 * kPi / 180.0, kHalfV = 42.5 / 2.0 * kPi / 180.0, kCell = 0.10;
  srf_engine::msgs::Transform cam, base;
  try {
    cam = tf_buffer_.lookup_transform("map", "camera_color_optical_frame").transform;
    base = tf_buffer_.lookup_transform("map", "base_link").transform;
  } catch (const std::exception&) {
    return 0.0;
  }
  const auto key = [&](double x, double y) { return std::make_pair(static_cast<int>(std::floor(x / kCell)), static_cast<int>(std::floor(y / kCell))); };
  std::set<std::pair<int, int>> viewed, hit;
  const srf_engine::msgs::Point o = srf_engine::math::apply(cam, srf_engine::msgs::Point{0.0, 0.0, 0.0});
  for (int i = 0; i < 5; ++i) {
    for (int j = 0; j < 4; ++j) {
      const double u = -1.0 + 2.0 * i / 4.0, v = -1.0 + 2.0 * j / 3.0;
      const auto p = srf_engine::math::apply(cam, srf_engine::msgs::Point{std::tan(kHalfH) * u, std::tan(kHalfV) * v, 1.0});
      const double dz = p.z - o.z;
      if (dz >= -1e-3) continue;  // 바닥을 안 향한다 (수평 위)
      const double s = -o.z / dz, x = o.x + s * (p.x - o.x), y = o.y + s * (p.y - o.y);
      if (std::hypot(x - o.x, y - o.y) <= 2.5) viewed.insert(key(x, y));
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& s : seen_) {
    if (!wanted_.count(s.category)) continue;
    const auto w = srf_engine::math::apply(base, s.base);
    hit.insert(key(w.x, w.y));
    viewed.insert(key(w.x, w.y));
  }
  double best = -1e9;
  for (const auto& k : viewed) {
    double& v = interest_[k];
    v = hit.count(k) ? std::min(v + pol_.head.dwell_hit, pol_.head.dwell_max) : std::max(v - pol_.head.dwell_empty, -pol_.head.dwell_max);
    best = std::max(best, v);
  }
  return viewed.empty() ? 0.0 : best;
}

void MissionManagerNode::show_target(const std::optional<srf_engine::msgs::Point>& at, const std::string& name) {
  if (!at) {
    (void)call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("map_marker/remove", srf_engine::msgs::String{"target_object"});
    return;
  }
  srf_engine::msgs::MapMarker m;
  m.name = "target_object";
  m.kind = "mission";  // 물체 마커 (dynamic · object_detector) 가 아니다 — 대상 고르기에 안 섞인다
  m.owner = "mission_manager";
  m.persistent = false;
  m.pose.position = srf_engine::msgs::Point{at->x, at->y, 0.0};
  m.pose.orientation = srf_engine::math::from_yaw(0.0);
  m.scale = srf_engine::msgs::Vector3{0.14, 0.14, 0.14};
  m.properties = {{"color", "#ff00ff"}, {"label", "target_object " + name}, {"radius", "0.14"}};
  srf_engine::msgs::MapMarkers out;
  out.header = srf_engine::msgs::Header{now(), "map"};
  out.markers.push_back(std::move(m));
  (void)call_service<srf_engine::msgs::MapMarkers, srf_engine::msgs::Bool>("map_marker/upsert", out);
}

void MissionManagerNode::set_phase(const std::string& phase, const std::string& target) {
  if (phase == phase_ && target == phase_target_) return;
  logger().info("MissionManager: [상태] %s%s%s → %s%s%s", phase_.empty() ? "-" : phase_.c_str(), phase_target_.empty() ? "" : " ", phase_target_.c_str(),
                phase.empty() ? "-" : phase.c_str(), target.empty() ? "" : " ", target.c_str());
  phase_ = phase;
  phase_target_ = target;
  static const std::map<std::string, std::string> kSound{{"search 이동", "mission_search"}, {"탐색", "mission_search"}, {"대상 이동", "mission_target"},
                                                         {"lockon 접근", "mission_lockon"}, {"pick", "mission_pick"}, {"bin 이동", "mission_deliver"},
                                                         {"귀환", "mission_home"}};
  if (const auto it = kSound.find(phase); it != kSound.end()) beep(it->second);
}

void MissionManagerNode::beep(const std::string& sound) {
  logger().info("MissionManager: [소리] %s", sound.c_str());
  publish<srf_engine::msgs::String>("buzzer/play", srf_engine::msgs::String{sound});
}

void MissionManagerNode::publish_status(const std::string& state, const std::string& command, const std::string& detail) {
  srf_engine::Json out = srf_engine::Json::object();
  out["state"] = state;
  out["command"] = command;
  out["detail"] = detail;
  out["phase"] = phase_;
  out["target"] = phase_target_;
  out["waiting"] = !waiting_reason_.empty();  // 상자가 막아 비키기를 기다린다
  out["waiting_reason"] = waiting_reason_;
  publish<srf_engine::msgs::String>("recycle/status", srf_engine::msgs::String{out.dump()}, srf_engine::QOS_LATCHED);
  if (state == "running") skills_.detail(skills_.holder("팔"), phase_.empty() ? detail : "[" + phase_ + "] " + detail);  // 팔 · 바퀴 스킬은 한 번에 하나 — 그 스킬의 진행 글
  publish_skills();
}

}  // namespace rl_recycling
