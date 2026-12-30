// 다가가기 스킬 (바퀴 · 팔 · 카메라, 사용자 2026-12-13): 3D 형태 마커 (shape_*) 중 내 자리에서 가장 가까운 것 (또는 {"target": 이름}) 으로 간다.
//   설 자리: 마커의 긴 축 (상자 안의 선) 을 따라 바라보는 방향 — 로봇이 보면 물체가 세로로 놓인다 (손가락이 몸 옆으로 닫혀 폭을 가로질러 쥔다).
//   긴 축의 두 끝 중 둘레가 더 넓은 쪽 (지도 벽까지 거리) 을 고른다. 서 있는 것 (긴 축 없음) 은 8 방향 중 가장 넓은 쪽.
//   물체 가운데가 몸 정면 lockon.pick_x_m 에 오게 선다. 길은 nav_cell (drive), 가는 동안 고개는 그 마커 쪽 (lock on)
#include <algorithm>
#include <cmath>
#include <map>
#include <cstdio>
#include <cstdlib>

#include "nodes/mission/mission_manager_node.hpp"
#include "srf_engine/math.hpp"

namespace rl_recycling {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

// lock on 한 형태 마커 (locked) — 없으면 이름 (wanted) · 가장 가까운 형태 마커
std::optional<srf_engine::msgs::MapMarker> MissionManagerNode::target_near(const srf_engine::msgs::Point& at, double radius) {
  // 대상은 자리로 이어 간다 (사용자 2026-12-15): 그 자리 radius 안 가장 가까운 형태 마커 — 번호가 바뀌었으면 검출기의 lock on 도 그리로 옮긴다.
  //   이름 · "로봇에 가장 가까운 것" 으로 대신하면 마커가 잠깐 없을 때 옆 물체 (16 cm 옆 캔 · 뒤 상자) 로 넘어가 거기를 잡으려 했다
  std::optional<srf_engine::msgs::MapMarker> best;
  double best_d = radius;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& m : markers_.markers)
      if (m.name.rfind("shape_", 0) == 0)
        if (const double d = std::hypot(m.pose.position.x - at.x, m.pose.position.y - at.y); d < best_d) best_d = d, best = m;
  }
  if (best && !std::any_of(best->properties.begin(), best->properties.end(), [](const auto& kv) { return kv.key == "locked" && kv.value == "yes"; })) try {
      (void)call_service<srf_engine::msgs::String, srf_engine::msgs::String>("object_detector/shape_lock", srf_engine::msgs::String{"{\"name\":\"" + best->name + "\"}"});
      logger().info("MissionManager: [대상] (%.2f, %.2f) 의 물체가 %s 로 바뀌었다 (%.0f cm) → 그것을 lock on", at.x, at.y, best->name.c_str(), best_d * 100);
    } catch (const std::exception&) {
    }
  return best;
}

std::optional<srf_engine::msgs::MapMarker> MissionManagerNode::lock_target(const std::string& wanted) {
  std::optional<srf_engine::msgs::MapMarker> best;
  srf_engine::msgs::Point me{};
  try {
    const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
    me = {t.x, t.y, 0.0};
  } catch (const std::exception&) {
  }
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& m : markers_.markers) {
    if (m.name.rfind("shape_", 0) != 0) continue;
    if (std::any_of(m.properties.begin(), m.properties.end(), [](const auto& kv) { return kv.key == "locked" && kv.value == "yes"; })) return m;
    const auto d = [&](const srf_engine::msgs::MapMarker& k) { return std::hypot(k.pose.position.x - me.x, k.pose.position.y - me.y); };
    if ((!wanted.empty() && m.name == wanted) || (wanted.empty() && (!best || d(m) < d(*best)))) best = m;
  }
  return best;
}

// 투명 페트 가운데: 깊이 가운데 (near, base_link) 15 cm 안의 YOLO 페트 검출 상자 가운데 (base_bbox) — 깊이는 끝 조각만 나와 가운데가 8 cm 틀렸다 (사용자 2026-12-14)
std::optional<srf_engine::msgs::Point> MissionManagerNode::pet_center(const srf_engine::msgs::Point& near) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::optional<srf_engine::msgs::Point> best;
  double best_d = 0.15;
  for (const auto& o : seen_)
    if (o.category == "pet" && o.base_bbox)
      if (const double d = std::hypot(o.base_bbox->x - near.x, o.base_bbox->y - near.y); d < best_d) best_d = d, best = o.base_bbox;
  return best;
}

std::optional<MissionManagerNode::LiveShape> MissionManagerNode::live_shape(Handle& handle, int generation, const srf_engine::msgs::Point& near) {
  // 검출기가 매 장 낸 덩어리 (object_detector/shapes) 중 lock on 한 마커 번호와 같은 것 — 지금 깊이 그대로 (마커는 여러 장을 모아 번질 수 있다:
  //   번진 마커 가운데 15 cm 안에서 찾다가 진짜 덩어리를 못 찾아 마커 값으로 허공을 쥐었다, 사용자 2026-12-13). 번호가 없으면 마커 가까운 것 (30 cm 안)
  std::string locked;
  if (const auto t = lock_target("")) locked = t->name;
  const std::int64_t want = locked.rfind("shape_", 0) == 0 ? std::atoll(locked.c_str() + 6) : -1;
  std::int64_t seq = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    seq = shapes_seq_;
  }
  srf_engine::Json report;
  for (int k = 0; k < 40 && alive(handle, generation); ++k) {  // 새 장 (2 s 까지 — 로봇 시간)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (shapes_seq_ > seq) {
        report = shapes_report_;
        break;
      }
    }
    sim_sleep(0.05);
  }
  if (!report["shapes"].is_array()) return std::nullopt;
  srf_engine::msgs::Transform map_from_base;
  try {
    map_from_base = tf_buffer_.lookup_transform("map", "base_link").transform;
  } catch (const std::exception&) {
    return std::nullopt;
  }
  std::optional<LiveShape> best;
  double best_d = 0.30;
  for (const auto& sh : report["shapes"].as_array()) {
    if (!sh["base"].is_array() || sh["rejected"].is_string()) continue;
    LiveShape f;
    const auto& b = sh["base"].as_array();
    f.center = {b[0].as_double(), b[1].as_double(), b[2].as_double()};
    const auto& z = sh["size"].as_array();
    f.footprint = {z[1].as_double(), z[0].as_double()};
    f.height = z[2].as_double();
    f.axis_yaw = sh["axis"].as_double();
    f.elongation = sh["elongation"].as_double(1.0);
    // 보이는 겉면 보정: 깊이는 카메라 쪽 겉면만 보여 점들의 가운데가 실제 중심보다 카메라 쪽으로 치우친다 (누운 캔 2.3 cm 앞을 쥐어 손가락이 한쪽에 걸렸다,
    //   진실값과 맞춤 2026-12-13) → 카메라에서 먼 쪽 (바닥 위 방향) 으로 반지름 × 0.85 (누운 것은 높이 / 2, 선 것은 짧은 폭 / 2)
    try {
      const auto cam = tf_buffer_.lookup_transform("base_link", "camera_depth_optical_frame").transform.translation;
      const double vx = f.center.x - cam.x, vy = f.center.y - cam.y, n = std::hypot(vx, vy);
      const bool lying = f.height <= f.footprint[1] || f.height <= pol_.pick.standing_top_m;  // 8 cm 아래는 누운 것 (서 있는 물품은 10 cm 넘는다)
      const double shift = 0.85 * (lying ? f.height : f.footprint[0]) / 2.0;
      if (n > 1e-3) f.center.x += shift * vx / n, f.center.y += shift * vy / n;
    } catch (const std::exception&) {
    }
    if (sh["id"].is_number() && sh["id"].as_int() == want) return f;  // lock on 한 것
    const auto w = srf_engine::math::apply(map_from_base, srf_engine::msgs::Point{f.center.x, f.center.y, f.center.z});
    if (const double d = std::hypot(w.x - near.x, w.y - near.y); d < best_d) best_d = d, best = f;
  }
  return best;
}

MissionManagerNode::SkillEnd MissionManagerNode::skill_approach(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result) {
  publish_status("running", "approach", "다가가기");
  srf_engine::msgs::Pose2D robot;
  try {
    const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    robot = {tf.translation.x, tf.translation.y, srf_engine::math::yaw_of(tf.rotation)};
  } catch (const std::exception& e) {
    return {"failed", std::string("로봇 위치가 없다: ") + e.what()};
  }
  // 1) 대상: 이름이 있으면 그것, 없으면 가장 가까운 형태 마커
  const std::string wanted = args["target"].as_string();
  std::optional<srf_engine::msgs::MapMarker> target;
  std::optional<srf_engine::msgs::OccupancyGrid> map;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    map = map_;
    for (const auto& m : markers_.markers) {
      if (m.name.rfind("shape_", 0) != 0 || (!wanted.empty() && m.name != wanted)) continue;
      // YOLO 가 상자로 센 형태 마커는 대상이 아니다 (사용자 2026-12-14) — 이름으로 고른 것은 그대로
      if (wanted.empty() && std::any_of(m.properties.begin(), m.properties.end(), [](const auto& kv) { return kv.key == "class" && kv.value == "box"; })) continue;
      const auto d = [&](const srf_engine::msgs::MapMarker& k) { return std::hypot(k.pose.position.x - robot.x, k.pose.position.y - robot.y); };
      if (!target || d(m) < d(*target)) target = m;
    }
  }
  if (!target) return {"failed", wanted.empty() ? "형태 마커가 없다 (형태 감지 · 스캔으로 먼저 찍는다)" : "형태 마커가 없다: " + wanted};
  const std::string name = target->name;
  const auto& c = target->pose.position;
  target_at_ = c;  // 이 대상의 자리 — 다음 단계들이 이 자리로 대상을 이어 간다
  const double axis = srf_engine::math::yaw_of(target->pose.orientation);  // 긴 축 (scale.x 방향)
  set_phase("다가가기", name);
  try {  // lock on — 마커가 진한 색 · locked 로 보이고, 크기가 바뀌어 합쳐져도 검출기가 넘겨받는다
    (void)call_service<srf_engine::msgs::String, srf_engine::msgs::String>("object_detector/shape_lock", srf_engine::msgs::String{"{\"name\":\"" + name + "\"}"});
  } catch (const std::exception& e) {
    logger().warn("MissionManager: [다가가기] lock on 실패: %s", e.what());
  }
  // 2) 그 물체로 간다 — 설 자리는 drive 가 물체 둘레 30 cm 원에서 고른다 (stand_point, 사용자 2026-12-15). 가는 동안 고개는 그 마커 쪽 (lock on)
  result["target"] = name;
  std::string error;
  // 누운 물체는 장축 두 끝 중 가까운 곳에 먼저 선다 (사용자 2026-12-15) — 서 있는 것은 장축이 위아래라 원에서
  const bool standing = std::any_of(target->properties.begin(), target->properties.end(), [](const auto& kv) { return kv.key == "pose" && kv.value == "standing"; });
  const Drive d = drive(handle, generation, {{c.x, c.y, 0.0}}, false, error, &c, standing ? std::nullopt : std::optional<double>(axis));
  try {
    const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    const auto b = srf_engine::math::apply(srf_engine::math::inverse(tf), c);
    result["front_cm"] = std::round(b.x * 1000) / 10.0;
    result["side_cm"] = std::round(b.y * 1000) / 10.0;
    logger().info("MissionManager: [다가가기] %s 도착 — 물체 몸 앞 (%.1f, %.1f) cm, 긴 축 어긋남 %.0f°", name.c_str(), b.x * 100, b.y * 100,
                  std::remainder(axis - srf_engine::math::yaw_of(tf.rotation), kPi) * 180 / kPi);
  } catch (const std::exception&) {
  }
  if (d == Drive::Stopped) return {"stopped", "다가가기: 중지"};
  if (d != Drive::Arrived) return {"failed", "다가가기: " + error};
  return {"done", name + " 앞에 섰다"};
}

// 3D lockon 마커 접근 (depth) (바퀴 · 팔 · 카메라, 사용자 2026-12-13): 다가간 뒤부터는 깊이만 본다 (팔은 내려다보기 자세 — 위에서 내려다본다) — lock on 한 형태 마커 (locked) 를 다시 읽으며
//   그 물체를 쥘 손끝 (쥘 높이 · 그 위 pre_grasp) 에 IK 가 나오고, 누운 것은 긴 축이 몸 앞과 10° 안이 될 때까지 몸을 조금씩 옮긴다 (10 번까지).
//   한 번: 설 자리 (긴 축 끝, 물체 가운데가 몸 정면 lockon.pick_x_m) 를 새 마커로 다시 구해 → 그쪽으로 돌고 (뒤면 반대로) → 가고 · 물러나고 → 방향을 맞춘다
MissionManagerNode::SkillEnd MissionManagerNode::skill_approach_fine(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result) {
  publish_status("running", "approach_fine", "3D lockon 마커 접근 (depth)");
  // 접근하는 동안 YOLO 로 종류를 센다 (사용자 2026-12-13): 잴 때마다 물체 20 cm 안에 나온 종류 한 표 — 안 잡힌 번은 건너뛴다.
  //   2 표 이상 · 2 등보다 많으면 그 종류를 lock on 마커에 class 로 적는다 (1 등이 바뀌면 다시). 끝나면 YOLO 는 처음 상태로
  set_watch(true);
  struct WatchOff {
    MissionManagerNode& self;
    ~WatchOff() { self.set_watch(false); }  // 다른 스킬 (주행 트래킹) 이 켜 둔 것은 set_watch 가 안 끈다
  } watch_off{*this};
  std::map<std::string, int> votes;
  std::string written;  // 마커에 적은 종류
  const auto vote = [&](const std::string& shape, const srf_engine::msgs::Point& at_base) {
    std::string seen;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      double best = pol_.lockon.near_vote_m;
      for (const auto& o : seen_)
        if (const double d = std::hypot(o.base.x - at_base.x, o.base.y - at_base.y); o.has_base && d < best) best = d, seen = o.category == "obstacle" ? "box" : o.category;
    }
    if (seen.empty()) return;
    ++votes[seen];
    std::string top;
    int first = 0, second = 0;
    for (const auto& [c, v] : votes) {
      if (v > first) second = first, first = v, top = c;
      else if (v > second) second = v;
    }
    logger().info("MissionManager: [3D lockon 접근] YOLO → %s (1 등 %s %d 표 · 2 등 %d 표)", seen.c_str(), top.c_str(), first, second);
    if (first < 2 || first <= second || top == written) return;
    try {
      (void)call_service<srf_engine::msgs::String, srf_engine::msgs::String>("object_detector/set_shape_class", srf_engine::msgs::String{"{\"name\":\"" + shape + "\",\"class\":\"" + top + "\"}"});
      written = top;
      logger().info("MissionManager: [3D lockon 접근] %s 의 종류를 %s 로 적었다", shape.c_str(), top.c_str());
    } catch (const std::exception& e) {
      logger().warn("MissionManager: [3D lockon 접근] 종류를 못 적었다: %s", e.what());
    }
  };
  const auto tally = [&] {
    auto j = srf_engine::Json::object();
    for (const auto& [c, v] : votes) j[c] = v;
    return j;
  };
  const std::string wanted = args["target"].as_string();
  std::optional<srf_engine::msgs::Point> last_at;  // 마지막으로 본 대상 자리 (map) — 대상은 이 자리로 이어 간다 (target_near)
  const auto locked = [&] { return last_at ? target_near(*last_at, 0.10) : lock_target(wanted); };
  double stand = pol_.lockon.pick_x_m;  // 설 거리 — 그 물체를 IK 로 쥘 수 있는 거리 중 기본 (pick_x_m) 에 가장 가까운 것 (매번 다시)
  // 마지막으로 본 lock on 물체 자리 (map) — 마커가 지워지면 (몸에 가려 · 바짝 붙어) 물러나 그 둘레 20 cm 의 형태 마커를 다시 lock on 한다
  if (args["x"].is_number() && args["y"].is_number()) last_at = srf_engine::msgs::Point{args["x"].as_double(), args["y"].as_double(), 0.0};
  if (target_at_) last_at = target_at_;  // 다가가기 · 앞 단계가 고친 자리가 먼저
  const auto& k = pol_.pick;
  // 회전이 막히면 (몸이 벽 · 상자에 걸려 충돌 감시가 세움 — 10 s 에 38°) 10 cm 물러나 남은 만큼 한 번 더 (사용자 2026-12-14)
  const auto turn_to = [&](double rad) {
    if (std::abs(rad) <= 0.05) return true;
    double before = 0.0;
    try {
      before = srf_engine::math::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
    } catch (const std::exception&) {
    }
    if (turn(handle, generation, rad, std::abs(rad) > 0.6 ? 1.0 : 0.3)) return true;
    if (!alive(handle, generation)) return false;
    logger().warn("MissionManager: [3D lockon 접근] 회전이 막혔다 → 10 cm 물러나 다시");
    back_out(handle, generation, 0.10);
    double now_yaw = before;
    try {
      now_yaw = srf_engine::math::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
    } catch (const std::exception&) {
    }
    const double left = std::remainder(rad - std::remainder(now_yaw - before, 2 * kPi), 2 * kPi);
    return std::abs(left) <= 0.05 || turn(handle, generation, left, std::abs(left) > 0.6 ? 1.0 : 0.3);
  };
  std::optional<srf_engine::msgs::Point> aim_map;  // lock on 물체 가운데 (map) — 앞 점이 그것이면 막은 것이 아니다
  const auto forward = [&](double meters) {  // 앞 라이다를 보며 — 남은 거리 + 몸 앞 끝 8 cm 보다 가까운 것 (가는 물체 자신은 빼고) 이 있으면 선다
    const int steps = static_cast<int>(meters / 0.006);
    // 간 거리는 odom 으로 잰다 — 0.1 s × 6 cm/s 를 세면 실기는 한 바퀴가 0.1 s 보다 길어 15 cm 명령에 18 cm 갔다 (몸 앞 22 → 19 cm, 2026-12-16)
    std::optional<srf_engine::msgs::Vector3> start;
    const auto odom_at = [&]() -> std::optional<srf_engine::msgs::Vector3> {
      try { return tf_buffer_.lookup_transform("odom", "base_link").transform.translation; } catch (const std::exception&) { return std::nullopt; }
    };
    start = odom_at();
    for (int i = 0; alive(handle, generation) && i < 2 * steps; ++i) {
      double gone = i * 0.006;
      if (start) if (const auto now_at = odom_at()) gone = std::hypot(now_at->x - start->x, now_at->y - start->y);
      if (gone >= meters - 0.01) break;  // 멈추는 동안 1 cm 더 간다
      if (!start && i >= steps) break;
      const auto f = front();
      // 앞 점이 lock on 물체 자신 (그 가운데 10 cm 안) 이면 막은 것이 아니다 — 정면 (좌우 4 cm) 만 빼서, 비스듬히 옆걸음할 때 물체를 장애물로 보고
      //   몇 cm 만 가고 섰다 (좌우 −15 → −4 cm 에 다섯 번, 사용자 2026-12-14)
      bool self = f && std::abs(f->y) <= 0.04;
      if (f && aim_map) try {
          const auto a = srf_engine::math::apply(srf_engine::math::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), *aim_map);
          self = self || std::hypot(f->x - a.x, f->y - a.y) < 0.10;
        } catch (const std::exception&) {
        }
      if (f && f->x < (meters - gone) + 0.08 && !self) {
        base(0.0);  // lock on 물체가 아닌 것 (상자 · 벽) 이 막았다 — 치우지 않고 선다. 다음 번에 다시 재고 간다
        break;
      }
      base(0.06);
      sim_sleep(0.1);
    }
    base(0.0);
  };
  // 팔은 내려다보기 자세 (위에서 내려다본다, 사용자 2026-12-13), joint1 만 lock on 마커 쪽 — 접근하는 동안 물체가 화면에 들게
  const auto look = [&]() {
    const auto t = locked();
    if (!t) return;
    try {
      const auto b = srf_engine::math::apply(srf_engine::math::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), t->pose.position);
      srf_manipulation::MoveGroupGoal goal;
      goal.joint_goal = {std::clamp(std::atan2(b.y, b.x + kArmYawX), -pol_.search.look_pan_rad, pol_.search.look_pan_rad), pose("cruise")[1], pose("cruise")[2], pose("cruise")[3]};
      goal.grip = pol_.pick.grip_open;
      goal.speed = pol_.search.look_speed;
      goal.cartesian = false;
      std::string why;
      if (!arm(handle, generation, goal, why)) logger().warn("MissionManager: [3D lockon 접근] 내려다보기 자세로 못 갔다: %s", why.c_str());
    } catch (const std::exception&) {
    }
  };
  auto tries = srf_engine::Json::array();
  // moves: 쥘 자리가 안 나올 때 몸을 옮겨 다시 재는 번 수 (기본 9 — 10 번 잰다). 0 이면 선 자리에서 한 번만 재고 끝 (분리수거: 다가가기가 이미 갈 수 있는
  //   가장 좋은 자리 (장축 끝) 에 섰으니 안 되면 바로 팔로 정렬한다, 사용자 2026-12-15)
  const int moves = args["moves"].is_number() ? static_cast<int>(args["moves"].as_int()) : 9;
  //   moves 0 이어도 최근접 접근은 한 번 한다: 원 위 설 자리 (30 cm) 에서 물체를 보고 서 있으니, 돌지 않고 곧게 IK 가 나오는 거리까지 다가가 다시 잰다 (사용자 2026-12-15)
  int close_in = moves == 0 ? 1 : 0;
  for (int i = 0; i <= moves + (moves == 0 ? 1 : 0) && alive(handle, generation); ++i) {
    look();
    sim_sleep(0.5);  // 깊이 몇 장으로 마커가 다시 재지게 (로봇 시간)
    auto m = locked();
    if (m && !std::any_of(m->properties.begin(), m->properties.end(), [](const auto& kv) { return kv.key == "locked" && kv.value == "yes"; }) && last_at &&
        std::hypot(m->pose.position.x - last_at->x, m->pose.position.y - last_at->y) > 0.20)
      m.reset();  // lock on 이 없어 가장 가까운 것을 받았는데 그 물체가 아니다
    if (!m && last_at) {
      // 마커가 지워졌다 (다가가기가 몸 앞 6.5 cm 까지 붙어 몸 영역에 들어가 깊이에서 빠졌다 — seed 42 2026-12-14): 15 cm 물러나 다시 보고, 그 자리 10 cm 안 형태 마커를 대상으로
      logger().warn("MissionManager: [3D lockon 접근] lock on 마커가 없다 → 15 cm 물러나 (%.2f, %.2f) 둘레를 다시 본다", last_at->x, last_at->y);
      back_out(handle, generation, 0.15);
      look();
      sim_sleep(1.0);
      m = target_near(*last_at, 0.10);  // 그 자리 10 cm 안만 — 옆 물체로 넘어가지 않는다
    }
    if (!m) return {"failed", "lock on 한 형태 마커가 없다 (먼저 '3D 마커 중 가까운 곳으로 접근')"};
    last_at = m->pose.position;
    target_at_ = last_at;
    srf_engine::msgs::Pose2D robot;
    srf_engine::msgs::Point b;
    double floor_z = 0.0;
    try {
      const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
      robot = {tf.translation.x, tf.translation.y, srf_engine::math::yaw_of(tf.rotation)};
      b = srf_engine::math::apply(srf_engine::math::inverse(tf), m->pose.position);
      floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
    } catch (const std::exception& e) {
      return {"failed", std::string("TF: ") + e.what()};
    }
    // 쥘 자리는 지금 깊이 한 장으로 (마커는 lock on — 어느 물체인지만): 가운데 · 윗면 높이 · 긴 축. 깊이로 못 잡으면 마커로
    bool standing = std::any_of(m->properties.begin(), m->properties.end(), [](const auto& kv) { return kv.key == "pose" && kv.value == "standing"; });
    double top = m->scale.z, axis = srf_engine::math::yaw_of(m->pose.orientation);
    const auto live = live_shape(handle, generation, m->pose.position);
    if (live) {
      const srf_engine::msgs::Point marker_b = b;
      b = {live->center.x, live->center.y, live->center.z}, top = live->height, standing = live->height > live->footprint[1] && live->height > pol_.pick.standing_top_m;
      if (live->elongation >= 1.3) axis = live->axis_yaw + robot.theta;
      logger().info("MissionManager: [3D lockon 접근] 지금 깊이: 몸 앞 (%.1f, %.1f) cm · 높이 %.1f cm · 길쭉함 %.1f — 마커와 (%+.1f, %+.1f) cm", b.x * 100, b.y * 100, top * 100, live->elongation,
                    (b.x - marker_b.x) * 100, (b.y - marker_b.y) * 100);
    } else {
      logger().warn("MissionManager: [3D lockon 접근] 지금 깊이에 %s 가 안 잡힌다 — 마커 값으로", m->name.c_str());
    }
    if (std::any_of(m->properties.begin(), m->properties.end(), [](const auto& kv) { return kv.key == "class" && kv.value == "pet"; }) || written == "pet")
      if (const auto pc = pet_center(b)) {  // 투명 페트: 가운데는 YOLO 상자로
        logger().info("MissionManager: [3D lockon 접근] 페트 가운데를 YOLO 상자로: 몸 앞 (%.1f, %.1f) cm (깊이와 %+.1f, %+.1f cm)", pc->x * 100, pc->y * 100, (pc->x - b.x) * 100, (pc->y - b.y) * 100);
        b.x = pc->x, b.y = pc->y;
      }
    const double z = floor_z + grip_height(k, top, standing);
    const double pitch = (standing ? k.wrist_standing_deg : k.wrist_lying_deg) * kPi / 180.0;
    const bool ik = grasp_reaches(b.x, b.y, z, k.pre_grasp_m, pitch * 180.0 / kPi, floor_z);  // 집기 (arm_to) 와 같이 선호 손목 둘레 각도 다
    // 긴 축 − 그리퍼 방향 (π 주기): 집을 때 그리퍼는 어깨 (joint1) 에서 물체 쪽을 본다 — 몸 방향으로 재면 옆에 있는 물체 (몸 앞 17, 19 cm) 가
    //   그리퍼로는 맞는데 −10 ~ −15° 로 "안 맞다" 가 되어 9 번 움직였다 (사용자 2026-12-14)
    const double off = standing ? 0.0 : std::remainder(axis - (robot.theta + std::atan2(b.y, b.x + kArmYawX)), kPi);
    char text[160];
    std::snprintf(text, sizeof(text), "%d: %s 몸 앞 (%.1f, %.1f) cm · 긴 축 %.0f° · IK %s", i + 1, m->name.c_str(), b.x * 100, b.y * 100, off * 180 / kPi, ik ? "됨" : "안 됨");
    tries.push(std::string(text));
    logger().info("MissionManager: [3D lockon 접근] %s", text);
    vote(m->name, b);
    if (ik && std::abs(off) < pol_.pick.max_axis_off_deg * kPi / 180.0) {
      // 섰는데 종류를 아직 못 정했으면 그 자리에서 몇 장 더 본다 (최대 6 장 — 바로 서면 한 표뿐이다)
      for (int extra = 0; written.empty() && extra < 6 && alive(handle, generation); ++extra) {
        sim_sleep(0.4);
        vote(m->name, b);
      }
      result["tries"] = tries;
      result["target"] = m->name;
      result["votes"] = tally();
      result["class"] = written;
      return {"done", m->name + " 를 쥘 수 있는 자리 (IK 됨) — " + std::to_string(i + 1) + " 번"};
    }
    if (i >= moves && close_in > 0) {  // 최근접 접근: 돌지 않고 몸 방향으로만 — 이 물체 (높이 · 손목) 를 쥘 수 있는 거리 (몸 앞 12 ~ 32 cm, 기본에 가장 가까운) 까지
      --close_in;
      std::optional<double> fit;
      for (double s = 0.12; s <= 0.3201; s += 0.01)
        if (grasp_reaches(s, b.y, z, k.pre_grasp_m, pitch * 180.0 / kPi, floor_z) && (!fit || std::abs(s - pol_.lockon.pick_x_m) < std::abs(*fit - pol_.lockon.pick_x_m)))
          fit = s;
      const double go = b.x - fit.value_or(pol_.lockon.pick_x_m);
      logger().info("MissionManager: [3D lockon 접근] 최근접 접근: 물체 몸 앞 %.0f cm → %.0f cm (%s %.0f cm)", b.x * 100, (b.x - go) * 100, go >= 0 ? "앞으로" : "뒤로",
                    std::abs(go) * 100);
      aim_map = srf_engine::math::apply(tf_buffer_.lookup_transform("map", "base_link").transform, b);
      if (go > 0.02) forward(go);
      else if (go < -0.02) back_out(handle, generation, -go);
      continue;
    }
    if (i >= moves) {  // 더 옮기지 않는다
      result["tries"] = tries;
      result["target"] = m->name;
      result["votes"] = tally();
      result["class"] = written;
      return {"failed", m->name + " 를 이 자리에서 쥘 수 없다 (IK " + std::string(ik ? "됨" : "안 됨") + " · 긴 축 " + std::to_string(static_cast<int>(std::round(off * 180 / kPi))) + "°)"};
    }
    // 설 자리를 새 마커로: 누운 것은 긴 축의 두 끝 중 몸 방향에 가까운 쪽, 서 있는 것은 지금 쪽에서
    const double h = standing ? robot.theta + std::atan2(b.y, b.x)
                              : (std::abs(std::remainder(axis - robot.theta, 2 * kPi)) <= kPi / 2 ? axis : axis + kPi);
    const auto c_map = srf_engine::math::apply(tf_buffer_.lookup_transform("map", "base_link").transform, b);  // 물체 가운데 (지금 깊이, map)
    aim_map = c_map;
    // 설 거리: 몸 앞 12 ~ 32 cm 중 이 물체 (높이 · 손목) 를 IK 로 쥘 수 있는 거리, 기본 (pick_x_m) 에 가장 가까운 것 (사용자 2026-12-14).
    //   고정 거리에서 "2 cm 더 다가선다" 는 키 큰 선 페트 (17 cm) 를 14 cm 까지 붙여 팔이 못 접혀 IK 가 영영 안 나왔다 — 키 큰 것은 더 떨어져야 한다
    if (!ik) {
      std::optional<double> fit;
      for (double s = 0.12; s <= 0.3201; s += 0.01)
        if (grasp_reaches(s, 0.0, z, k.pre_grasp_m, pitch * 180.0 / kPi, floor_z) && (!fit || std::abs(s - pol_.lockon.pick_x_m) < std::abs(*fit - pol_.lockon.pick_x_m)))
          fit = s;
      if (fit && std::abs(*fit - stand) > 0.005) logger().info("MissionManager: [3D lockon 접근] 이 높이 (손끝 바닥 위 %.0f cm) 는 몸 앞 %.0f cm 에서 IK 가 나온다 → 거기 선다", (z - floor_z) * 100, *fit * 100);
      if (fit) stand = *fit;
    }
    // 멀리서 정렬하고, 맞으면 그때 곧게 들어간다 (사용자 2026-12-14 — 물체 바로 앞에서 돌고 움직이다 몸으로 쳐 방향이 바뀌었다):
    //   긴 축이 그리퍼 방향과 10° 안이 아니면 설 거리 + 12 cm 자리에서 맞추고, 맞으면 그 방향 그대로 앞으로만 설 거리까지
    const bool aligned = std::abs(off) < pol_.pick.max_axis_off_deg * kPi / 180.0;
    const double go = aligned ? stand : stand + 0.12;
    if (!aligned && std::hypot(b.x, b.y) < 0.25) {  // 가까이서는 돌지 않는다 — 먼저 물러난다
      logger().info("MissionManager: [3D lockon 접근] 가깝고 (%.0f cm) 안 맞다 → 물러나 %.0f cm 에서 맞춘다", std::hypot(b.x, b.y) * 100, go * 100);
      back_out(handle, generation, std::max(0.05, go - b.x));
      continue;
    }
    const srf_engine::msgs::Point want{c_map.x - go * std::cos(h), c_map.y - go * std::sin(h), 0.0};
    const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    const auto e = srf_engine::math::apply(srf_engine::math::inverse(tf), want);
    if (const double dist = std::hypot(e.x, e.y); dist > 0.02) {
      const double facing = std::atan2(e.y, e.x);
      const bool behind = std::abs(facing) > kPi / 2;
      if (!turn_to(behind ? std::remainder(facing + kPi, 2 * kPi) : facing)) {
        if (!alive(handle, generation)) return {"stopped", "중지"};
        continue;  // 다음 회차에 다시 재고 움직인다
      }
      if (behind) back_out(handle, generation, dist);
      else forward(dist);
    }
    const auto tf2 = tf_buffer_.lookup_transform("map", "base_link").transform;
    if (!turn_to(std::remainder(h - srf_engine::math::yaw_of(tf2.rotation), 2 * kPi)) && !alive(handle, generation)) return {"stopped", "중지"};
  }
  result["tries"] = tries;
  result["votes"] = tally();
  result["class"] = written;
  if (!alive(handle, generation)) return {"stopped", "3D lockon 접근: 중지"};
  return {"failed", std::to_string(moves + 1) + " 번 재고 옮겨도 쥘 자리 (IK) 가 안 나왔다"};
}

}  // namespace rl_recycling
