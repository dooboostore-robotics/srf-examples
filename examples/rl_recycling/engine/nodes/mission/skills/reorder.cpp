// 3D lockon 마커 재정렬 (depth) (팔 · 그리퍼, 사용자 2026-12-14): 벽 · 모서리에 붙어 쥘 자리 (IK) 가 안 나오는 lock on 물체를 팔로 끌어내 집을 수 있게 만든다.
//   몸은 안 움직인다. 매번 지금 깊이로 물체 자리를 재고 (내려다보기 자세, joint1 만 물체 쪽) → 쥘 자리가 나오면 끝.
//   아니면 닫은 손끝을 바닥 가까이 내려 끈다: 물체 뒤 (벽 쪽) 에서 로봇 쪽으로, 또는 옆에서 가로질러 — 고르는 것 · 시작점 · 끄는 길이는 무작위 (같은 것을 되풀이해 막히지 않게).
//   최대 6 번. 손끝이 못 가는 시작점 (IK) 이면 그 번은 건너뛴다
//   누운 물체의 장축이 그리퍼 방향 (어깨 → 물체) 과 10° 넘게 어긋나 있으면 쥘 수 없다 — 그때는 장축 한 끝을 옆으로 밀어 돌린다 (사용자 2026-12-15:
//   다가가기가 갈 수 있는 가장 좋은 자리에 섰으니 몸이 아니라 팔로 맞춘다). 끝 = 쥘 자리 (IK) 와 장축이 다 맞을 때
#include <algorithm>
#include <cmath>
#include <random>

#include "nodes/mission/mission_manager_node.hpp"
#include "srf_engine/math.hpp"

namespace rl_recycling {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

MissionManagerNode::SkillEnd MissionManagerNode::skill_reorder_depth(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result) {
  publish_status("running", "reorder_depth", "3D lockon 마커 재정렬 (depth)");
  const std::string wanted = args["target"].as_string();
  // 대상은 자리로 이어 간다 (target_near) — 밀거나 끌면 물체가 움직이니 15 cm 안. 자리를 모르면 lock on 마커에서
  std::optional<srf_engine::msgs::Point> last_at;
  if (args["x"].is_number() && args["y"].is_number()) last_at = srf_engine::msgs::Point{args["x"].as_double(), args["y"].as_double(), 0.0};
  if (target_at_) last_at = target_at_;
  if (const auto first = last_at ? target_near(*last_at, 0.15) : lock_target(wanted)) last_at = first->pose.position;
  else return {"failed", "lock on 한 형태 마커가 없다 (먼저 '3D 마커 중 가까운 곳으로 접근')"};
  const auto& k = pol_.pick;
  std::mt19937 rng(std::random_device{}());
  std::uniform_real_distribution<double> u(0.0, 1.0);
  auto tries = srf_engine::Json::array();
  // 물체 쪽을 내려다보고 지금 깊이로 잰다 → 몸 기준 가운데 · 높이 · 반지름 · 쥘 자리 (IK) 가 나오나
  struct Seen {
    srf_engine::msgs::Point p;
    double top = 0.0, radius = 0.03, floor_z = 0.0;
    double axis = 0.0, length = 0.06;  // 바닥 장축 (base_link yaw) · 장축 길이
    double off = 0.0;                  // 장축 − 그리퍼 방향 (π 주기, 누운 것만)
    double max_off = 0.17;             // 이 안이면 그대로 집는다 (pick.max_axis_off_deg)
    bool standing = false, ik = false;
    [[nodiscard]] bool aligned() const { return standing || std::abs(off) < max_off; }
    [[nodiscard]] bool ok() const { return ik && aligned(); }
  };
  const auto see = [&]() -> std::optional<Seen> {
    const auto m = target_near(*last_at, 0.15);
    if (!m) return std::nullopt;
    last_at = m->pose.position;
    target_at_ = last_at;
    Seen s;
    s.max_off = k.max_axis_off_deg * kPi / 180.0;
    try {
      s.p = srf_engine::math::apply(srf_engine::math::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), m->pose.position);
      s.floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
    } catch (const std::exception&) {
      return std::nullopt;
    }
    srf_manipulation::MoveGroupGoal look;
    look.joint_goal = {std::clamp(std::atan2(s.p.y, s.p.x + kArmYawX), -pol_.search.look_pan_rad, pol_.search.look_pan_rad), pose("cruise")[1], pose("cruise")[2], pose("cruise")[3]};
    look.grip = k.grip_closed;  // 끌 때 손끝이 가늘게
    look.speed = pol_.search.look_speed;
    look.cartesian = false;
    std::string why;
    if (!arm(handle, generation, look, why)) logger().warn("MissionManager: [재정렬] 내려다보기 자세로 못 갔다: %s", why.c_str());
    sim_sleep(0.5);
    s.top = m->scale.z;
    s.standing = std::any_of(m->properties.begin(), m->properties.end(), [](const auto& kv) { return kv.key == "pose" && kv.value == "standing"; });
    s.radius = std::min(m->scale.x, m->scale.y) / 2.0;
    s.length = std::max(m->scale.x, m->scale.y);
    double robot_yaw = 0.0;
    try {
      robot_yaw = srf_engine::math::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
    } catch (const std::exception&) {
    }
    s.axis = srf_engine::math::yaw_of(m->pose.orientation) - robot_yaw;
    if (const auto live = live_shape(handle, generation, m->pose.position)) {
      s.p = {live->center.x, live->center.y, live->center.z}, s.top = live->height, s.standing = live->height > live->footprint[1] && live->height > pol_.pick.standing_top_m;
      s.radius = std::min(live->footprint[0], live->footprint[1]) / 2.0;
      s.length = std::max(live->footprint[0], live->footprint[1]);
      if (live->elongation >= 1.3) s.axis = live->axis_yaw;
    } else {
      logger().warn("MissionManager: [재정렬] 지금 깊이에 %s 가 안 잡힌다 — 마커 값으로", m->name.c_str());
    }
    const double z = s.floor_z + grip_height(k, s.top, s.standing);
    const double pitch = (s.standing ? k.wrist_standing_deg : k.wrist_lying_deg) * kPi / 180.0;
    s.ik = grasp_reaches(s.p.x, s.p.y, z, k.pre_grasp_m, pitch * 180.0 / kPi, s.floor_z);
    s.off = s.standing ? 0.0 : std::remainder(s.axis - std::atan2(s.p.y, s.p.x + kArmYawX), kPi);  // 접근 (depth) 과 같은 기준
    return s;
  };
  bool closed_in = false;  // 끌 자리가 멀어 한 번 다가갔다
  for (int i = 0; i < 6 && alive(handle, generation); ++i) {
    const auto s = see();
    if (!s) return {"failed", "lock on 한 형태 마커가 없어졌다"};
    if (s->ok()) {
      result["tries"] = tries;
      std::string ignore;
      (void)arm_pose(handle, generation, {}, "cruise", ignore);
      return {"done", i == 0 ? "이미 쥘 수 있는 자리다" : std::to_string(i) + " 번 만져 쥘 수 있는 자리가 됐다"};
    }
    // 팔이 닿는 거리 (몸 앞 30 cm) 밖이면 끌 수 없다 — 먼저 다가간다 (35 cm 에서 6 번 다 IK 밖으로 헛돌았다, 2026-12-14)
    if (std::hypot(s->p.x, s->p.y) > 0.30) {
      result["tries"] = tries;
      return {"failed", "몸 앞 " + std::to_string(static_cast<int>(std::hypot(s->p.x, s->p.y) * 100)) + " cm — 팔이 끌 수 있는 거리 (30 cm) 밖이다"};
    }
    if (s->ik && !s->aligned()) {
      // 장축 돌리기: 로봇에 가까운 장축 끝 (끝에서 2 cm 안쪽) 을 장축에 수직으로 민다 — 미는 쪽은 어긋남 (off) 을 줄이는 회전.
      //   끝 e = p + end·a·(L/2 − 2 cm), 미는 방향 = end·turn·n (n = a 의 왼쪽 수직, turn = −sign(off)): 끝을 n 쪽으로 밀면 반시계로 돈다
      const srf_engine::msgs::Point a{std::cos(s->axis), std::sin(s->axis), 0.0}, nrm{-a.y, a.x, 0.0};
      const double half = std::max(0.01, s->length / 2.0 - 0.02), turn = s->off > 0 ? -1.0 : 1.0;
      const auto end_at = [&](double end) { return srf_engine::msgs::Point{s->p.x + end * a.x * half, s->p.y + end * a.y * half, 0.0}; };
      const double push = std::clamp(half * std::abs(s->off), 0.03, 0.08), back = s->radius + 0.03;
      // 팔이 닿는 조합을 고른다: 가까운 끝 → 먼 끝, 높이는 물체 옆구리 → 3 cm → 5 cm. 시작점 (위 · 옆) · 끝점이 다 IK 로 닿아야 한다
      //   (닿는지 안 보고 몸 앞 27 cm · 바닥 위 1 cm 를 여섯 번 시도해 다 "IK 도달 불가" 였다, 사용자 2026-12-15)
      const auto reach = [&](const srf_engine::msgs::Point& q) { return grasp_reaches(q.x, q.y, q.z, 0.0, 60.0, s->floor_z); };
      const double near_end = std::hypot(end_at(1.0).x, end_at(1.0).y) <= std::hypot(end_at(-1.0).x, end_at(-1.0).y) ? 1.0 : -1.0;
      std::optional<std::array<srf_engine::msgs::Point, 2>> stroke;
      double end = near_end;
      for (const double e_sign : {near_end, -near_end}) {
        for (const double h : {std::clamp(s->top * 0.5, 0.015, 0.04), 0.03, 0.05}) {
          const auto e = end_at(e_sign);
          const srf_engine::msgs::Point dir{e_sign * turn * nrm.x, e_sign * turn * nrm.y, 0.0};
          const double z = s->floor_z + std::min(h, std::max(0.015, s->top - 0.005));
          const srf_engine::msgs::Point from{e.x - dir.x * back, e.y - dir.y * back, z}, to{e.x + dir.x * push, e.y + dir.y * push, z};
          if (reach(from) && reach(to) && reach({from.x, from.y, z + 0.08}) && reach({to.x, to.y, z + 0.08})) {
            stroke = std::array<srf_engine::msgs::Point, 2>{from, to}, end = e_sign;
            break;
          }
        }
        if (stroke) break;
      }
      if (!stroke) {
        logger().warn("MissionManager: [재정렬] %d: 장축 %.0f° 어긋남 — 어느 끝 · 높이로도 팔이 안 닿는다 → 끌어 당겨 가까이", i + 1, s->off * 180 / kPi);
        tries.push(std::to_string(i + 1) + ": 돌릴 자리에 팔이 안 닿는다 → 끌어 당긴다");
      } else {
      const auto from = (*stroke)[0], to = (*stroke)[1];
      const double z = from.z;
      const auto e = end_at(end);
      char text[200];
      std::snprintf(text, sizeof(text), "%d: 장축 %.0f° 어긋남 → %s 끝을 %.0f cm 밀어 돌린다 (몸 앞 (%.1f, %.1f) cm)", i + 1, s->off * 180 / kPi, end > 0 ? "앞" : "뒤",
                    (back + push) * 100, e.x * 100, e.y * 100);
      logger().info("MissionManager: [재정렬] %s", text);
      tries.push(std::string(text));
      std::string error;
      const bool ok = arm_to(handle, generation, {from.x, from.y, z + 0.08}, k.grip_closed, k.arm_fast, error) &&
                      arm_to(handle, generation, from, -1.0, k.arm_sweep, error) && arm_to(handle, generation, to, -1.0, k.arm_sweep * 0.5, error) &&
                      arm_to(handle, generation, {to.x, to.y, z + 0.08}, -1.0, k.arm_fast, error);
      if (!alive(handle, generation)) return {"stopped", "중지"};
      if (!ok) logger().warn("MissionManager: [재정렬] %d 번째 못 밀었다 (%s)", i + 1, error.c_str());
      continue;
      }
    }
    // 끄는 방향: 물체 → 로봇 (u) 이 기본 (벽에서 떼어 낸다). 옆 (v) 으로 가로지르기도 섞는다 — 무작위 순서로, 팔이 닿는 (시작 · 끝 · 위) 첫 방향
    //   (닿는지 안 보고 몸 앞 28 ~ 34 cm 를 여섯 번 시도해 다 "IK 도달 불가" 였다, 사용자 2026-12-15). 하나도 안 닿으면 다시 다가가야 한다
    const double n = std::max(1e-3, std::hypot(s->p.x, s->p.y));
    const srf_engine::msgs::Point to_robot{-s->p.x / n, -s->p.y / n, 0.0}, side{-to_robot.y, to_robot.x, 0.0};
    const auto reach = [&](const srf_engine::msgs::Point& q) { return grasp_reaches(q.x, q.y, q.z, 0.0, 60.0, s->floor_z); };
    std::vector<std::pair<srf_engine::msgs::Point, const char*>> dirs{{to_robot, "로봇 쪽"}, {side, "왼쪽"}, {{-side.x, -side.y, 0.0}, "오른쪽"}};
    std::shuffle(dirs.begin(), dirs.end(), rng);
    const double behind = s->radius + 0.03, length = 0.06 + 0.04 * u(rng), jitter = (u(rng) - 0.5) * 0.04;
    const double z = s->floor_z + std::clamp(s->top * 0.5, 0.015, 0.04);  // 물체 옆구리 (바닥에 안 긁히게 1.5 cm 위부터)
    std::optional<std::tuple<srf_engine::msgs::Point, srf_engine::msgs::Point, const char*>> pull;
    for (const auto& [dir, label] : dirs) {
      const srf_engine::msgs::Point perp{-dir.y, dir.x, 0.0};
      const srf_engine::msgs::Point from{s->p.x - dir.x * behind + perp.x * jitter, s->p.y - dir.y * behind + perp.y * jitter, z};
      const srf_engine::msgs::Point to{from.x + dir.x * (behind + length), from.y + dir.y * (behind + length), z};
      if (reach(from) && reach(to) && reach({from.x, from.y, z + 0.08}) && reach({to.x, to.y, z + 0.08})) {
        pull = std::make_tuple(from, to, label);
        break;
      }
    }
    if (!pull && !closed_in && s->p.x > 0.20) {  // 멀어 (몸 앞 23 ~ 28 cm) 물체 뒤에 팔이 안 닿는다 — 몸 앞 18 cm 까지 곧게 다가가 한 번 더 (seed 7, 2026-12-16)
      closed_in = true;
      logger().info("MissionManager: [재정렬] 몸 앞 %.0f cm — 끌 자리에 팔이 안 닿아 18 cm 까지 다가간다", s->p.x * 100);
      for (int k2 = 0; alive(handle, generation) && k2 < static_cast<int>((s->p.x - 0.18) / 0.006); ++k2) {  // 0.06 m/s × 0.1 s
        base(0.06);
        sim_sleep(0.1);
      }
      base(0.0);
      continue;
    }
    if (!pull) {
      result["tries"] = tries;
      std::string ignore;
      (void)arm_pose(handle, generation, {}, "cruise", ignore);
      return {"failed", "몸 앞 " + std::to_string(static_cast<int>(std::round(s->p.x * 100))) + " cm — 팔이 끌 자리에 안 닿는다 (다시 다가가야 한다)"};
    }
    const auto [from, to, label] = *pull;
    char text[200];
    std::snprintf(text, sizeof(text), "%d: 몸 앞 (%.1f, %.1f) cm %s → %s 으로 %.0f cm 끈다 (손끝 바닥 위 %.1f cm)", i + 1, s->p.x * 100, s->p.y * 100, s->standing ? "섰다" : "누웠다",
                  label, (behind + length) * 100, (z - s->floor_z) * 100);
    logger().info("MissionManager: [재정렬] %s", text);
    tries.push(std::string(text));
    std::string error;
    const bool ok = arm_to(handle, generation, {from.x, from.y, z + 0.08}, k.grip_closed, k.arm_fast, error) &&  // 위에서 내려간다 (물체를 누르지 않게)
                    arm_to(handle, generation, from, -1.0, k.arm_sweep, error) && arm_to(handle, generation, to, -1.0, k.arm_sweep * 0.5, error) &&
                    arm_to(handle, generation, {to.x, to.y, z + 0.08}, -1.0, k.arm_fast, error);
    if (!alive(handle, generation)) return {"stopped", "중지"};
    if (!ok) logger().warn("MissionManager: [재정렬] %d 번째 못 끌었다 (%s) — 다른 쪽으로", i + 1, error.c_str());
  }
  result["tries"] = tries;
  const auto s = see();
  std::string ignore;
  (void)arm_pose(handle, generation, {}, "cruise", ignore);
  if (s && s->ok()) return {"done", "6 번 만져 쥘 수 있는 자리가 됐다"};
  return {alive(handle, generation) ? "failed" : "stopped", std::string("6 번 만져도 쥘 수 없다") + (s && s->ik ? " (장축이 안 맞다)" : " (IK 안 됨)")};
}

}  // namespace rl_recycling
