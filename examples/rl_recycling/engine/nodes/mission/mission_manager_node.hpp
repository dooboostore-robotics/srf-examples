#pragma once

#include <any>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <limits>
#include <optional>
#include <map>
#include <random>
#include <set>
#include <thread>
#include <string>
#include <vector>

#include "nodes/map_cells.hpp"
#include "nodes/nav/nav_cell_planner_node.hpp"
#include "robot_body.hpp"
#include "nodes/mission/grasp.hpp"
#include "nodes/mission/mission_policy.hpp"
#include "nodes/mission/skills/skills.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/net/rpc_reader.hpp"
#include "srf_engine/net/rpc_writer.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/node.hpp"
#include "srf_manipulation/nodes/move_group_node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_engine/util/json.hpp"

// 분리수거 미션 노드 (examples/recycling-ws/docs/mission.md):
//   분리수거해: 탐색 경로 (마커 search_N) 1번 자리까지 셀 이동 → 탐색 점마다 가서 둘러본다 (높게 · 숙여 · 발밑, 고개 좌우 + 몸 한 바퀴)
//               → 대상 (캔·페트·종이 마커) 이 보이면: 집고 → 그 종류 회수통 approach 로 가서 넣고 → 마지막 탐색 점으로 돌아와 이어 탐색
//   중지하고 처음위치로: 하던 것을 멈추고 robot_home 으로 셀 이동
//   action  recycle (goal·feedback·result = String): viz 분리수거 탭의 명령 문장 "분리수거해" · "중지하고 처음위치로"
//   service recycle/stop (Trigger): 하던 미션 중지 (그 자리에 선다) — 스킬 전부
//   topic   recycle/status (String JSON, 래치): {"state": idle|running|done|failed|stopped, "command", "detail", "phase", "target", "waiting", "waiting_reason"}
//   스킬 (skills/skills.hpp): goal 은 명령 문장 또는 {"skill":"pose","name":"stow"} — 같은 자원을 쓰는 스킬이 돌면 거부
//   service skills/stop (String {"skill"}): 그 스킬 중지 · topic skills/status (String JSON, 래치): 바뀔 때 + 1 초마다
//   부르는 것: object_detector/set_watch (SetBool) · object_detector/seen (구독) · bt_navigator navigate_through_poses
//   길을 막은 상자는 밀거나 치우지 않는다: costmap 의 장애물이라 돌아가고, 길이 없으면 서서 기다리다 (waiting) 그 목표를 뒤로 미룬다
//   cmd_vel_recycle: 물건 · 회수통에 붙는 걸음, 충돌 감시가 보지 않는다 — 라이다로 직접 선다
namespace rl_recycling {

// action "recycle" (goal·feedback·result 모두 String) 을 네트워크로 주고받는 코덱.
//   srf 의 도메인 액션 코덱 등록 방식 (srf/net/rpc.hpp register_action_codec). 로봇(mission)과 viz-web 양쪽이 부른다.
inline void register_recycle_action_codec() {
  static std::once_flag once;
  std::call_once(once, [] {
    const auto encode = [](const std::any& value) -> std::vector<std::uint8_t> {
      const auto* text = std::any_cast<srf_engine::msgs::String>(&value);
      if (text == nullptr) return {};
      srf_engine::net::RpcWriter w;
      w.str(text->data);
      return std::move(w.data);
    };
    const auto decode = [](const std::uint8_t* data, std::size_t size) -> std::any {
      srf_engine::net::RpcReader r(data, size);
      srf_engine::msgs::String text{r.str()};
      if (!r.ok()) return {};
      return std::any(std::move(text));
    };
    srf_engine::net::ActionCodec codec;
    codec.name = "recycle";
    codec.encode_goal = encode;
    codec.decode_goal = decode;
    codec.encode_feedback = encode;
    codec.decode_feedback = decode;
    codec.encode_result = encode;
    codec.decode_result = decode;
    srf_engine::net::register_action_codec(std::move(codec));
  });
}

// 명령 문장 → 스킬 이름 ("recycle" · "home" (중지하고 처음위치로) · "track"). 모르는 문장이면 nullopt
std::optional<std::string> parse_command(const std::string& text);
// 탐색 경로: 마커 kind=search (search_1, search_2, … 번호 순) 의 자리·방향. 없으면 빈 목록
std::vector<srf_engine::msgs::Pose2D> search_route(const srf_engine::msgs::MapMarkers& markers);
// 찾을 물체: object_detector 마커 중 찾는 종류 (wanted) · 두 번 넘게 본 것 · 넘긴 것 (skipped: 이름 → 그때 본 횟수, 5번 더 보이면 다시) 아님 · (x, y) 에서 range 안 — 가장 가까운 것
const srf_engine::msgs::MapMarker* pick_target(const srf_engine::msgs::MapMarkers& markers, const std::set<std::string>& wanted,
                                        const std::map<std::string, int>& skipped, double x, double y, double range);
// object_detector/seen 한 장 (RealSense) 의 물체들: 종류 · 3D 자리 (base_link, 찍은 때) · 화면 세로 가운데 (0~1000). 3D 없는 것은 뺀다
struct SeenObject {
  std::string category;
  srf_engine::msgs::Point base;
  double cy = 500.0;
  double cx = 500.0;
  bool has_base = true;
  std::optional<srf_engine::msgs::Point> base_bbox;  // 검출 상자 가운데를 물체 중심 높이에 투영 (base_link) — 투명 페트 가운데
  double axis_yaw = std::numeric_limits<double>::quiet_NaN();  // 깊이 덩어리의 바닥 위 긴 축 (base_link, rad)
  double elongation = 0.0;
  double image_angle = std::numeric_limits<double>::quiet_NaN();  // 검출 모델이 준 화면 속 긴 축 (도, 0 = 화면 가로)
  double image_angle_confidence = 0.0;
  std::int64_t track_id = -1;  // object_detector 트랙 (seen 의 track.id) — 없으면 -1  // 깊이로 3D 를 잡았다 (아니면 화면 상자만 — 그리퍼 사이 시야 맞추기에만 쓴다)
};
// with_boxes: 3D 없는 상자도 (화면 자리 cx·cy 만) 넣는다
std::vector<SeenObject> parse_seen(const srf_engine::Json& seen, bool with_boxes = false);
// 팔 (joint1~4) 자세에서 카메라 (link5 에서 본 cam) 와 손끝 (그리퍼 사이) 의 base_link 자리 — URDF 기구학
// 쥘 수 있나: 선호 손목 (prefer_deg) 에서 40° 안쪽 (~ 90°) 의 어느 각도로든 위 (z + pre) · 쥐는 높이 (z) 둘 다 IK 가 나온다 — arm_to 가 고르는 것과 같은 기준
bool grasp_reaches(double x, double y, double z, double pre, double prefer_deg, double footprint_z);
std::array<srf_engine::msgs::Point, 2> arm_camera_tcp(const std::array<double, 4>& q, const srf_engine::msgs::Point& cam, double footprint_z);
// 그리퍼 축 (손목 → 손끝) 이 at 을 지나고 at 이 카메라 화면 안에 드는 팔 자세 — 손끝이 at 에서 standoff 쯤, 손목 pitch_deg 쪽.
//   그런 자세가 없으면 (멀다) 카메라 광축이 at 을 지나는 자세. 둘 다 없으면 nullopt
//   joint1 은 j1_min ~ j1_max 안에서만 (joint1 = 0 은 몸 뒤)
//   camera_first: 카메라 광축 자세를 먼저 (트래킹 — 카메라를 물체에서 0.3 m 쯤 두면 그리퍼 축 자세에서는 물체가 화면 위 끝에 걸려 잘렸다)
std::optional<std::array<double, 4>> aim_joints(const srf_engine::msgs::Point& at, const srf_engine::msgs::Point& cam, double footprint_z, double standoff, double pitch_deg,
                                               double j1_min = -2.82, double j1_max = 2.82, bool camera_first = false);
// 화면 서보 (skills/track.cpp): 팔 q 에서 물체 obj (base_link) 가 + 시선 (ray: 광학 x/z · y/z) 에서 벗어난 각 (가로 · 세로 rad) 과 카메라 → 물체 거리.
//   link5_camera: TF link5 → camera_color_optical_frame
std::array<double, 3> servo_error(const std::array<double, 4>& q, const srf_engine::msgs::Transform& link5_camera, const srf_engine::msgs::Point& obj,
                                  const std::array<double, 2>& ray, double footprint_z);
// 주행 트래킹 (skills/drive_track.cpp): 팔 q (joint2~4 는 그대로) 에서 물체 obj 를 + 시선 (ray) 가로에 둘 joint1 — 가로 각 오차를 joint1 로 뉴턴 한 걸음. 못 풀면 q[0]
double joint1_aim(const std::array<double, 4>& q, const srf_engine::msgs::Transform& link5_camera, const srf_engine::msgs::Point& obj, const std::array<double, 2>& ray, double footprint_z);
// 흔들림 줄이기 한 틱: 목표 aim 을 want 쪽으로 smooth 만큼 (저역 통과). aim 이 q 에서 deadband (rad) 안이면 그 자리,
//   밖이면 넘은 만큼만 joint1 을 옮긴다 (한 틱 max_step 까지 — 속도 제한). 돌려줌 {다음 joint1, 다음 aim}
std::array<double, 2> joint1_follow(double q, double aim, double want, double deadband, double smooth, double max_step);
// 한 걸음: 물체가 + 시선 위 · 카메라에서 standoff 에 오게 (+ 에 두기가 먼저 — 닿지 않으면 거리는 덜 맞춘다) 남은 오차의 gain 만큼, 관절마다 max_step 까지
std::array<double, 4> visual_servo_step(const std::array<double, 4>& q, const srf_engine::msgs::Transform& link5_camera, const srf_engine::msgs::Point& obj,
                                        const std::array<double, 2>& ray, double standoff, double pitch_rad, double footprint_z, double gain, double max_step);
// 몸 앞 통로 (base_link, x > 몸 앞 끝 0.07 · |y| < half_width) 안 가장 가까운 라이다 점 (base_link). 없으면 nullopt
std::optional<srf_engine::msgs::Point> front_point(const srf_engine::msgs::LaserScan& scan, const srf_engine::msgs::Transform& base_from_scan, double half_width);
// 지도 점 (x, y) 이 object_detector 가 올린 물체 (회수통 빼고) 둘레 (반경 radius + margin) 안이면 그 마커
const srf_engine::msgs::MapMarker* object_at(const srf_engine::msgs::MapMarkers& markers, double x, double y, double margin);
// 이동 스킬 목표: {"marker": 이름} (그 마커 자리 · 방향) 또는 {"x","y"} (방향은 from 에서 가는 쪽). "yaw" (rad) 를 주면 그 방향. 못 정하면 nullopt (error)
std::optional<srf_engine::msgs::Pose2D> goto_goal(const srf_engine::Json& args, const srf_engine::msgs::MapMarkers& markers, const srf_engine::msgs::Pose2D& from, std::string& error);
// 둘러보기 스킬: after 에 새로 생긴 object_detector 마커 — before 에 같은 이름이나 same_m 안 마커가 있던 것은 뺀다
std::vector<srf_engine::msgs::MapMarker> new_markers(const srf_engine::msgs::MapMarkers& before, const srf_engine::msgs::MapMarkers& after, double same_m = 0.15);

class MissionManagerNode final : public srf_engine::Node {
 public:
  // aim_offset: artifacts/rl_recycling/configs/ 아래 그리퍼 조준 offset 파일 (시뮬레이터는 sim_ 것)
  // camera: 손목 RealSense 화각 (object_detector 와 같은 값)
  // footprint: 로봇 몸 (robot_body.hpp — costmap 과 같은 것)
  // camera_hfov_deg: 손목 RealSense 컬러 수평 화각 (트래킹이 화면 자리를 각도로 바꾼다)
  MissionManagerNode(srf_engine::Context& context, std::vector<srf_engine::msgs::Point> footprint, std::string aim_offset = "offset/real_vla_gripper_offset.json", double camera_hfov_deg = 70.36);
  ~MissionManagerNode() override;

  MissionManagerNode(const MissionManagerNode&) = delete;
  MissionManagerNode& operator=(const MissionManagerNode&) = delete;

 private:
  using Server = srf_engine::ActionServer<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String>;
  using Handle = srf_engine::ServerGoalHandle<srf_engine::msgs::String, srf_engine::msgs::String>;
  using MoveClient = srf_engine::ActionClient<srf_manipulation::MoveGroupGoal, srf_manipulation::MoveGroupFeedback,
                                       srf_manipulation::MoveGroupResult>;
  using VlaClient = srf_engine::ActionClient<srf_engine::msgs::String, srf_engine::msgs::String, srf_engine::msgs::String>;  // vla_pilot 의 vla_pick
  using ThroughClient = srf_engine::ActionClient<srf_nav::NavigateThroughPosesGoal, srf_nav::NavigateThroughPosesFeedback,
                                          srf_nav::NavigateThroughPosesResult>;
  enum class Drive { Arrived, Found, Stopped, Failed };
  struct Target {  // 찾은 물체 (object_detector 마커 — depth 로 잰 자리·긴 축·크기)
    std::string name, category;
    srf_engine::msgs::Point map;
    double yaw = 0.0;
    srf_engine::msgs::Vector3 size;
  };

  struct SkillEnd {
    std::string state, detail;  // state: done · failed · stopped
  };
  srf_engine::msgs::String run(Handle& handle);  // 스킬 하나: 자원을 쥐고 → run_skill → 상태판에 끝
  srf_engine::msgs::String run_skill(Handle& handle, const std::string& command, const std::string& text, const srf_engine::Json& args);
  srf_engine::msgs::String remember(const srf_engine::Json& args);  // 기억: 이름 붙인 위치 마커 넣기 · 지우기 (object_detector/remember · forget)
  SkillEnd skill_track(Handle& handle, int generation, const std::string& target, srf_engine::Json& result);  // skills/track.cpp — target: 트랙 id · 마커 이름 ("" = + 에 가장 가까운 것)
  // 화면 서보 상태 (skills/track.cpp): 물체 자리는 odom 에 (검출 사이는 TF 로 예측), 틱마다 arm_servo/joint_target
  struct Tracker {
    std::string wanted;                     // 트랙 id (숫자) · 마커 이름 · "" (+ 에 가장 가까운 것)
    std::string category;                   // hint 로 찾을 때 이 종류만
    std::optional<srf_engine::msgs::Point> hint;   // 처음 볼 자리 (map) — 보기 전에는 여기를 겨눈다
    double hint_m = 0.35;
    double standoff = 0.30;                 // 카메라 → 물체 (m)
    std::array<double, 4> q{};              // 낸 관절
    srf_engine::msgs::Transform link5_camera;
    double footprint_z = 0.0;
    std::int64_t want_id = -1, track_id = -1;
    bool has = false, confirmed = false, lost_now = false;  // 겨눌 자리가 있다 · 눈으로 봤다 · 지금 놓쳤다
    srf_engine::msgs::Point odom;                  // 물체 자리 (odom)
    std::string category_seen;
    std::optional<SeenObject> fresh;        // 이번 틱에 새로 본 대상 (base_link, 찍은 때)
    double fresh_yaw = 0.0;                 // 그때 몸 방향 (odom)
    std::array<double, 2> cross{500.0, 500.0}, last_px{0.0, 0.0}, bias{0.0, 0.0};  // bias: 상자 가운데 − 3D 투영 (화면 px)
    std::array<double, 3> error{};  // 낸 관절로 본 남은 오차 (가로 · 세로 rad, 카메라 거리)
    int ticks = 0;
    std::array<double, 4> step{};  // 앞 틱에 낸 관절 걸음
    int seq = -1;
    std::chrono::steady_clock::time_point started{}, seen_at{}, actual_at{};
    std::optional<std::array<double, 4>> actual;
    int frames = 0, hits = 0, in_cross = 0, lost = 0, jumps = 0;  // 시험 숫자 (track_stats)
    double max_speed = 0.0, speed = 0.0;  // 실제 관절 속도 최대 · 이번 틱 (rad/s)
    bool still = false;                  // 이번 본 장: 물체 · 몸이 서 있었다
    bool joint1_only = false;            // 주행 자세 그대로 joint1 만 (다가가기 — 사용자 2026-12-10: lock on 때 팔이 막 움직인다)
    double aim1 = 0.0;                   // joint1_only: 저역 통과한 joint1 목표
  };
  bool track_begin(Tracker& tr, std::string& error);
  bool track_tick(Tracker& tr);  // 50 ms 기다리고 한 틱 (track_see + 팔 네 관절 화면 서보). 겨눌 자리가 없으면 false (주행 자세 쪽으로)
  void track_see(Tracker& tr);   // 50 ms 기다리고 새 검출로 물체 자리 (odom) · 트랙 id 를 잇는다 — 팔은 안 움직인다 (주행 트래킹도 쓴다)
  std::array<double, 2> track_ray(const std::array<double, 2>& px) const;  // 화면 자리 (0~1000) → 광학 시선 (x/z, y/z)
  srf_engine::msgs::String drive_track(Handle& handle, const srf_engine::Json& args);
  srf_engine::msgs::String grip_check(Handle& handle);  // skills/grip.cpp — 잡기 확인 (계속, 자원 없음)
  SkillEnd skill_place(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result);
  SkillEnd skill_bin_approach(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result);  // skills/grip.cpp — 쥔 것 종류의 회수통 approach 로 이동만
  SkillEnd skill_bin_place(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result);  // skills/grip.cpp — 회수통 앞에서 팔로 넣기만 (바퀴는 물러날 때만)
  SkillEnd skill_bin_close(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result);  // skills/grip.cpp — 회수통 앞면까지 붙기만 (넣지 않는다)  // skills/grip.cpp — 넣기  // skills/drive_track.cpp — 주행 트래킹 (계속, 감지처럼 run_skill 밖: goto 와 같이 돈다)
  void track_end(Tracker& tr);
  double track_lost_s(const Tracker& tr) const;  // 마지막 본 뒤 (못 봤으면 시작 뒤) 초
  std::optional<srf_engine::msgs::Point> track_where(const Tracker& tr);  // 지금 base_link 자리 (예측)
  srf_engine::Json track_stats(const Tracker& tr);
  SkillEnd skill_pose(Handle& handle, int generation, const std::string& name, srf_engine::Json& result);  // skills/pose.cpp
  SkillEnd skill_goto(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result);  // skills/goto.cpp
  SkillEnd skill_approach(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result);
  std::optional<srf_engine::msgs::MapMarker> lock_target(const std::string& wanted);
  // 그 자리 (map) radius 안 가장 가까운 형태 마커 — 대상은 이름이 아니라 자리로 이어 간다. 번호가 바뀌었으면 검출기 lock on 도 옮긴다
  std::optional<srf_engine::msgs::MapMarker> target_near(const srf_engine::msgs::Point& at, double radius);
  std::optional<srf_engine::msgs::Point> target_at_;  // 지금 대상의 마지막 자리 (map) — 다가가기 · 접근 · 재정렬이 고치고, 접근 · 재정렬 · 집기가 이 자리로 대상을 찾는다
  std::optional<srf_engine::msgs::Point> pet_center(const srf_engine::msgs::Point& near);  // skills/approach.cpp — YOLO 상자로 본 투명 페트 가운데 (base_link)
  // 지금 본 물체 하나 (PC object-detector 의 object_detector/shapes — 로봇은 depth 로 직접 재지 않는다, 사용자 2026-12-15)
  struct LiveShape {
    srf_engine::msgs::Vector3 center;   // base_link (m): x 앞 · z 중심 높이
    double axis_yaw = 0.0;              // 바닥 위 긴 축 방향 (base_link yaw, rad)
    double elongation = 1.0;            // 긴 축 / 짧은 축
    std::array<double, 2> footprint{};  // 바닥 위 짧은 변 · 긴 변 (m)
    double height = 0.0;                // 바닥 위 윗면 높이 (m)
  };
  // lock on 한 형태 마커 번호의 것부터 (없으면 near (map) 30 cm 안 가장 가까운 것)
  std::optional<LiveShape> live_shape(Handle& handle, int generation, const srf_engine::msgs::Point& near);
  SkillEnd skill_recycle(Handle& handle, int generation, srf_engine::Json& result);  // skills/recycle.cpp — 셀마다 스캔 → 접근 → 접근(depth) · 종류 → pick(depth) → 넣기
  SkillEnd skill_reorder_depth(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result);  // skills/reorder.cpp — 벽 · 모서리의 lock on 물체를 팔로 끌어내 쥘 수 있게
  bool vla_pick(Handle& handle, int generation, const std::string& name, const std::string& category, const srf_engine::msgs::Point& at, std::string& error);  // skills/pick.cpp — 집기 방식 vla
  SkillEnd skill_pick_depth(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result);  // skills/pick.cpp — lock on 마커를 깊이로 본 그대로 집는다
  SkillEnd skill_approach_fine(Handle& handle, int generation, const srf_engine::Json& args, srf_engine::Json& result);  // skills/approach.cpp — lock on 마커를 깊이로 보며 IK 가 나올 때까지 몸을 옮긴다  // skills/approach.cpp — 가장 가까운 형태 마커의 긴 축 끝 (둘레 넓은 쪽) 으로
  SkillEnd skill_look_around(Handle& handle, int generation, srf_engine::Json& result);  // skills/look_around.cpp
  SkillEnd skill_action(Handle& handle, int generation, const std::string& name, srf_engine::Json& result, const std::function<bool()>& stop = {});  // skills/action.cpp — 팔 행동 (actions_)
  const std::array<double, 4>& pose(const std::string& name) const;  // poses_ 의 관절 — 없으면 예외 "자세 없음: …"
  void publish_skills();
  // 셀 이동: 지금 자리 → 자리들 (goals) 을 차례로. look 이면 가는 동안 wanted 가 보이면 멈춘다 (Found, found_ 에 종류)
  // aim (map): 가는 동안 고개를 그 마커 쪽으로 (1.5 m 안). look: 탐색 — 고개를 천천히 위아래로 (발밑까지)
  // axis (map yaw): 갈 곳이 바닥에 누운 물체면 그 장축 — 설 자리는 장축 두 끝 중 가까운 곳이 먼저 (stand_point)
  // heading (map yaw): 회수통 approach 마커 방향 — 설 자리는 그 방향을 보고 서는 곳 (갈 곳 뒤쪽) 이 가장 먼저 (stand_point)
  Drive drive(Handle& handle, int generation, const std::vector<srf_engine::msgs::Pose2D>& goals, bool look, std::string& error,
              const srf_engine::msgs::Point* aim = nullptr, std::optional<double> axis = std::nullopt, std::optional<double> heading = std::nullopt);  // 갇히면 뒤로 빼고 다시 (2번)
  void back_out(Handle& handle, int generation, double meters);
  // 여기서 앞으로 dx · dyaw 만큼 가면 몸이 벽 (지도) 이나 local costmap 의 막힌 칸에 새로 닿나 (drive.check_body)
  bool would_touch(double dx, double dyaw);
  std::vector<srf_engine::msgs::Point> blocked_cells();  // 그 칸들 (몸 기준, 0.6 m 안, 5 cm) + 회수통 구역 — 앞턱 (2.5 cm) 은 라이다 · 지도에 없다
  // 돌 자리가 없으면 곧게 앞이나 뒤로 (reach 까지) 옮겨 낸다 (drive.check_body). 옮길 곳이 없으면 false — 부른 쪽이 물러난다
  bool make_room(Handle& handle, int generation, double reach);
  void settle(Handle& handle, int generation, const srf_engine::msgs::Pose2D& goal);
  std::optional<srf_engine::msgs::Pose2D> last_entry_;  // 마지막 drive 의 (마지막 목표) 원 위 진입점
  std::optional<srf_engine::msgs::Pose2D> exit_via_;    // 회수통 approach 에 들어간 진입점 — 다음 drive 가 먼저 지나 나간다 (한 번)
  bool bin_stand_ = false;
  std::optional<srf_engine::msgs::Point> bin_turn_at_;  // 회수통 앞에서 통 쪽으로 돈 자리 (map) — 앞면까지 붙은 뒤 나갈 때 여기까지 곧게 물러나 돈다  // 회수통 approach 로 가는 drive — stand_point 원이 50 cm
  std::optional<srf_engine::msgs::Pose2D> last_stand_;  // 마지막 drive 의 설 자리 (stand_point)
  std::vector<srf_engine::msgs::Pose2D> refused_stands_;  // 이번 drive 에서 controller 가 길을 거부한 설 자리들
  // 갈 곳 둘레 30 cm 원 위 설 자리 (갈 곳을 바라본다) — 원 · 고른 자리를 지도 마커로도.
  //   axis 가 있으면 (누운 물체의 장축) 1 순위: 장축 두 끝 중 지금 자리에서 가까운 곳 (몸 사각형이 다 빈 칸이면), 아니면 다른 끝.
  //   heading 이 있으면 (회수통 approach) 가장 먼저: 마커 방향을 보고 서는 곳 (몸 사각형이 다 빈 칸이면).
  //   둘 다 안 되면 (또는 axis 없음): 5° 씩 72 곳 중 몸 사각형 (footprint) 안 빈 칸이 가장 많은 곳들 중 지금 자리에서 가장 가까운 곳
  std::optional<srf_engine::msgs::Pose2D> stand_point(const srf_engine::msgs::Point& target, const std::string& label, std::optional<double> axis = std::nullopt, std::optional<double> heading = std::nullopt);
  void clear_deck(Handle& handle, int generation);  // 차체 위에 떨어진 것을 팔로 쳐내 바닥에 떨군다
  Drive drive_once(Handle& handle, int generation, const std::vector<srf_engine::msgs::Pose2D>& goals, bool look, std::string& error,
                   const srf_engine::msgs::Point* aim = nullptr, std::optional<double> axis = std::nullopt, std::optional<double> heading = std::nullopt);
  bool alive(Handle& handle, int generation) const { return generation_.load() == generation && !handle.is_cancel_requested(); }
  void set_watch(bool on);
  std::optional<Target> visible_target();                  // 로봇 둘레 (kSeeRange) 에 찾는 물체가 있으면
  std::optional<Target> refresh(const Target& t, double radius = 0.15);
  std::optional<bool> holding(std::string& why);  // 쥐고 있나: 전류 (있으면) · 그리퍼 위치. 모르면 nullopt (끝까지 닫혔는데 전류가 없다)
  bool crowded(double radius);
  void room_to_turn(Handle& handle, int generation);  // 제자리 돌기 전: 지금 방향 앞뒤 12 cm 안에서 지도 벽과 가장 먼 곳으로 곧게 옮긴다  // 몸 (base_link) 둘레 radius 안에 지도 벽 · 라이다 점 (상자) 이 있나 — 제자리에서 돌면 몸 뒤 모서리가 0.24 m 원을 쓴다
  bool still_on_floor(const std::string& category, const srf_engine::msgs::Point& spot);  // 그 자리 (map, floor_match_m) 트랙이 집은 뒤에 다시 보였나 (object_detector/tracks)          // 같은 이름 마커의 새 자리 (없으면 nullopt)
  // tcp (base_link) 가 heights 높이마다 팔이 닿게: 안 닿으면 몸을 앞뒤로 (15 cm 까지) 옮기고 tcp 를 다시 잰다
  bool fit_reach(Handle& handle, int generation, srf_engine::msgs::Point& tcp, const std::vector<double>& heights, std::string& error);
  // 그리퍼 사이 시야로 맞춘다: 손 위 (height) 에서 손목 카메라 화면의 물체 상자 가운데를 손끝이 비치는 화면 자리로 오게 p (base_link) 를 고친다
  bool deliver(Handle& handle, int generation, const std::string& category, std::string& error);
  // 그 종류 회수통 approach 마커로 셀 이동 (deliver 의 1 단계 · 회수통 approach 스킬). approach_out · bin_out: 찾은 approach 마커 이름 · 회수통 구역
  bool drive_to_bin(Handle& handle, int generation, const std::string& category, std::string& error, std::string* approach_out = nullptr,
                    std::optional<srf_engine::msgs::MapZone>* bin_out = nullptr);
  std::optional<srf_engine::msgs::MapZone> find_bin(const std::string& category);  // 그 종류 회수통 구역 (zone kind=bin)
  std::optional<srf_engine::msgs::Point> bin_front(const std::optional<srf_engine::msgs::MapZone>& bin);  // 통 앞면 (몸 기준) — 라이다, 가렸으면 구역 · TF
  // approach (통 바로 앞) 에서 짧게 던져 넣는다: 3번 관절을 뒤로 젖혔다가 앞으로 휘두르며 그리퍼를 연다 (deliver.toss_*)
  //   tried = false 면 던지지 않았다 (팔이 통 위에 안 닿는다 · 통 마커 없음) — 부른 쪽이 다가가 놓는다
  bool toss_in_bin(Handle& handle, int generation, const std::string& category, const std::optional<srf_engine::msgs::MapZone>& bin, std::string& error,
                   bool& tried);
  // 통 위로 팔을 뻗어 놓고 든 뒤 조금 물러난다 (deliver 의 3 단계 · 회수통에 place 스킬). front_at: 통 앞면 (몸 기준)
  bool put_in_bin(Handle& handle, int generation, const std::string& category, const std::optional<srf_engine::msgs::MapZone>& bin,
                  const srf_engine::msgs::Point& front_at, std::string& error);
  // approach 에서 통 앞면까지 붙는다 (deliver 의 2 단계 · 회수통 접근 스킬) — 몸 기준 앞면. 몸 잡아 두기 (holding_base_) 는 부른 쪽이
  std::optional<srf_engine::msgs::Point> close_to_bin(Handle& handle, int generation, const std::string& category,
                                                      const std::optional<srf_engine::msgs::MapZone>& bin, std::string& error);
  bool release(Handle& handle, int generation, std::string& error);  // 그리퍼를 연다 (쥔 것을 놓는다)
  // stop: 이게 true 를 내면 (걸음마다 본다) Found 로 멈춘다 — 없으면 찾는 종류 (wanted_) 가 눈에 보일 때
  Drive look_around(Handle& handle, int generation, std::string& error, const std::function<bool()>& stop = {});  // 선 자리에서 고개·몸을 돌려 본다 (Found · Arrived = 다 봤다)
  bool turn(Handle& handle, int generation, double radians, double speed = 1.6);  // 제자리 회전 (cmd_vel_nav — 충돌 감시를 받는다). 못 돌면 false
  std::optional<srf_engine::msgs::Point> front();                 // 원본 scan 으로 몸 앞 통로의 가장 가까운 점 (base_link)
  std::optional<srf_engine::msgs::Point> blocker(double stop_x);  // 그 점이 stop_x 보다 가깝고 지도의 벽 · 회수통이 아니면 그 자리 (map) — 상자
  // 지도에 오른 물건 (종류가 나온 형태 마커) 의 바닥 자리 (map, 2.5 cm 점). 라이다보다 낮아 costmap 이 모른다. aim 둘레 12 cm 의 것 (지금 집으러 가는 것) 은 뺀다
  std::vector<srf_engine::msgs::Point> known_items(const srf_engine::msgs::Point* aim);
  void show_items(const std::vector<srf_engine::msgs::Point>& points);  // global costmap 의 known_items 로 (매번 통째로 바꾼다, 빈 것 = 없다)
  bool pass_items_ = false;  // 이번 drive: 물건을 피해 갈 길이 없어 전처럼 지나간다
  std::vector<srf_engine::msgs::Point> obstacles();  // 지금 라이다에 보이는 것 중 지도의 벽 · 회수통이 아닌 점들 (map)
  bool box_blocks(bool refused);  // 못 간 것이 상자 탓인가. refused: 길은 있는데 controller 가 거부했다
  bool on_static(double x, double y) const;  // 지도의 벽 · 회수통 자리인가 (mutex_ 를 쥐고, map_ 이 있을 때)
  bool beside_wall();                        // 몸이 지도 벽에 닿아 있나 (costmap 한 칸 여유)
  void set_waiting(const std::string& reason);  // recycle/status 의 waiting · waiting_reason ("" = 안 기다린다)
  bool wait_blocked(const std::string& reason);  // 막혀서 기다린다고 알린다. drive.blocked_wait_s 가 지났으면 false (path_blocked_)
  std::vector<srf_engine::msgs::Point> body() const { return carrying_ ? carrying_footprint(footprint_) : footprint_; }
  void set_body(bool carrying);  // carrying_ 과 함께 costmap 의 footprint · 충돌 감시의 다각형을 바꾼다
  struct Carrying {  // 쥐고 가는 동안: 끝나면 (넣음 · 떨어뜨림 · 실패 · 중지) 앞 상태로 되돌린다
    explicit Carrying(MissionManagerNode& node) : self(node), was(node.carrying_) { self.set_body(true); }
    ~Carrying() { self.set_body(was); }
    Carrying(const Carrying&) = delete;
    Carrying& operator=(const Carrying&) = delete;
    MissionManagerNode& self;
    const bool was;
  };
  bool arm(Handle& handle, int generation, srf_manipulation::MoveGroupGoal goal, std::string& error, const std::function<bool()>& stop = {});  // stop 이 참이면 그 자리에서 멈춘다 (false)
  bool arm_pose(Handle& handle, int generation, const std::array<double, 4>& q, const std::string& preset, std::string& error);  // 관절 자세 또는 자세 이름 (poses_ — stow · cruise …)
  // prefer: 먼저 해 볼 손목 각 (도, 아래로 +) — 서 있는 것 집기는 88 (위에서), 그 밖 60
  bool arm_to(Handle& handle, int generation, const srf_engine::msgs::Point& tcp, double grip, double speed, std::string& error, double prefer = 60.0);
  void base(double vx, double wz = 0.0);  // cmd_vel_recycle (0 = 선다)
  double turn_room(double* angle = nullptr);  // angle: 가장 가까운 점의 방향 (rad, 앞 0)  // 앞 (±40°) 밖 라이다 최소 거리 — 제자리로 돌아도 몸이 안 닿나 (shortcut: 라이다 중심 기준 원, 몸 다각형은 안 본다)
  void sim_sleep(double seconds);  // 로봇 시간으로 기다린다 (배속과 같은 뜻)
  void publish_status(const std::string& state, const std::string& command, const std::string& detail);

  std::unique_ptr<Server> server_;
  std::unique_ptr<ThroughClient> through_;
  std::unique_ptr<MoveClient> move_;
  std::unique_ptr<VlaClient> vla_;
  srf_engine::Subscription<srf_engine::msgs::LaserScan> scan_subscription_;
  srf_engine::Subscription<srf_engine::msgs::OccupancyGrid> map_subscription_;
  std::optional<srf_engine::msgs::OccupancyGrid> map_;  // 정적 지도 (벽 · 회수통) — 라이다로 막은 것이 지도에 없으면 상자
  std::optional<srf_engine::msgs::LaserScan> scan_;
  srf_engine::Subscription<srf_engine::msgs::Image> color_subscription_;
  srf_engine::msgs::Image color_;  // 손목 RealSense 마지막 컬러 (mutex_) — 트래킹이 화면 비율을 본다
  std::vector<srf_engine::msgs::Point> footprint_;  // 로봇 몸이 바닥을 차지하는 모양 (base_link, robot_body.hpp)
  double camera_hfov_deg_ = 70.36;
  srf_engine::Subscription<srf_engine::msgs::JointState> joint_subscription_;
  std::optional<std::array<double, 5>> joints_;
  double grip_current_ = 0.0 / 0.0;  // 그리퍼 모터 전류 (A, joint_states effort) — 없으면 NaN
  std::atomic<bool> recycle_ending_{false};  // 분리수거가 끝나며 YOLO 를 끈다 (set_watch)
  std::atomic<bool> carrying_{false};     // 쥔 채 회수통으로 가는 중 — drive 가 걸음마다 쥐고 있나 본다
  std::atomic<bool> holding_base_{false};  // 팔이 움직이는 동안도 cmd_vel_recycle 로 세워 둔다
  bool head_held_ = false;  // 미션이 고개를 직접 쥐었다 (arm_joint_command_mission) — 다음 MoveIt 동작 전에 mux timeout (0.5 s) 만큼 놓는다
  std::string aim_offset_file_;
  std::array<double, 2> aim_offset_px_{0.0, 0.0};  // artifacts/rl_recycling/configs/<aim_offset_file_> (명령마다 다시 읽는다)
  double pet_standing_pull_m_ = 0.0;               // 같은 파일 pet_standing_pull_m — 선 페트 집기 자리를 몸 쪽으로 (깊이 카메라마다 다르다)
  std::mutex poses_mutex_;      // poses_ 바꾸기 · skills/status 읽기 (스킬 코드는 그 스킬만 바꾸니 그냥 읽는다)
  std::vector<ArmPose> poses_;  // 팔 자세 (artifacts/rl_recycling/configs/poses/manipulator.json — 명령마다 다시 읽는다)
  std::vector<ArmAction> actions_;  // 팔 행동 (같은 파일의 actions — 자세를 차례로)
  SkillBoard skills_;
  srf_engine::Timer skills_timer_;            // skills/status 1 초마다
  std::atomic<bool> drive_track_stop_{false};
  std::atomic<bool> grip_check_stop_{false};
  std::string held_category_;  // 지금 쥔 것의 종류 (줍기 · 분리수거가 쥐면, 넣으면 비운다) — mutex_
  std::atomic<int> arm_moving_{0};                // arm() (MoveIt) 이 팔을 움직이는 중 — 주행 트래킹이 비켜 준다
  std::atomic<double> drive_track_sent_{-1e9};    // 주행 트래킹이 arm_servo 에 마지막으로 낸 때 (로봇 시간) — arm() 이 mux 가 풀릴 때까지 기다린다
  std::chrono::steady_clock::time_point joints_at_{};  // 마지막 joint_states (mutex_) — 끊겼다 다시 오면 OpenCR 가 다시 켜진 것 → 수납
  MissionPolicy pol_;      // 지금 명령의 정책 (run() 이 명령마다 artifacts/rl_recycling/configs/policy/mission/<이름>.yaml 에서 다시 읽는다)
  std::string waiting_reason_;                  // 상자가 막아 기다리는 까닭 ("" = 안 기다린다)
  double blocked_since_ = -1.0;                 // 이 자리 (blocked_at_ 30 cm 안) 에서 막힌 때 (로봇 시간)
  srf_engine::msgs::Point blocked_at_;
  std::atomic<bool> path_blocked_{false};       // 마지막 drive 가 막힌 채 시간이 다 돼 그만뒀다 — 분리수거가 그 목표를 뒤로 미룬다
  srf_tf::Buffer tf_buffer_;
  std::unique_ptr<srf_tf::TransformListener> tf_listener_;
  srf_engine::Subscription<srf_engine::msgs::OccupancyGrid> costmap_subscription_;
  std::optional<srf_engine::msgs::OccupancyGrid> local_costmap_;  // mutex_
  srf_engine::Subscription<srf_engine::msgs::MapMarkers> markers_subscription_;
  srf_engine::Subscription<srf_engine::msgs::String> seen_subscription_;
  srf_engine::Subscription<srf_engine::msgs::String> tracks_subscription_, held_subscription_, shapes_subscription_;
  srf_engine::Json shapes_report_ = srf_engine::Json::object();  // object_detector/shapes 마지막 (mutex_) — 이 장의 덩어리 (지금 깊이) · lock on 번호로 고른다
  std::int64_t shapes_seq_ = 0;
  int held_points_ = -1;       // object_detector/held: 손끝 둘레 깊이 점 수 (mutex_)
  double held_at_ = -1e9;      // 그 시각 (로봇 시간)
  srf_engine::Json tracks_ = srf_engine::Json::array();  // object_detector/tracks (mutex_) — 감지 결과 · 집은 자리 다시 보기 · 트래킹
  std::vector<SeenObject> seen_;  // 마지막 RealSense 검출 (mutex_)
  int seen_seq_ = 0;
  double seen_stamp_ = 0.0;  // 그 영상을 찍은 때 (로봇 시간) — 트래킹이 그때 TF 로 3D 를 odom 에 둔다
  std::vector<SeenObject> seen_view_;  // 마지막 RealSense 검출 상자 전부 (3D 없는 것도) — 그리퍼 사이 시야 맞추기 (mutex_)
  std::optional<std::array<double, 2>> seen_gripper_;  // 그 영상에서 손끝이 비치는 화면 자리 (0~1000)
  std::mutex mutex_;
  srf_engine::msgs::MapMarkers markers_;
  std::set<std::string> wanted_;           // 아직 안 넣은 종류 (찾는 것)
  std::optional<Target> found_;            // 찾은 물체 (drive · look_around 가 채운다)
  std::map<std::string, int> skipped_;     // 집기·넣기를 못 해 넘긴 마커 → 그때 본 횟수 (5번 더 보이면 다시 고른다)
  // 눈으로 한 번도 못 본 채 lock on 을 놓친 자리 (종류 · map) → 횟수. 세 번이면 그 둘레 10 cm 마커는 헛것 (검출기가 박스·벽을 이름만 바꿔 계속 부른다)
  struct Ghost {
    std::string category;
    double x = 0.0, y = 0.0;
    int count = 0;
  };
  std::vector<Ghost> ghosts_;
  void skip_ghosts();  // mutex_ 를 쥐고 부른다: 헛것 자리의 마커를 skipped_ 에 넣는다
  // lock on 막판 (집는 자리 20 cm 안) 에 눈으로 본 종류 다수 — 마커 종류와 다르면 이 종류 통에 넣는다 (마커 종류만 믿고 종이를 캔 통에 넣었다, seed 16·25·33)
  std::string eyed_category_;
  std::optional<srf_engine::msgs::Point> lock_far_;
  std::optional<srf_engine::msgs::Point> seen_at_;
  double lock_stand_x_ = 0.0;  // lock on 이 설 거리 (0 = lockon.pick_x_m) — VLA 집기 앞에서는 pick.vla.start_m
  std::string aim_category_;
  std::map<std::pair<int, int>, double> interest_;  // 공간 관심 지도 (map 10 cm 칸) — 탐색 고개 훑기 머무름. 미션마다 비운다
  double update_interest();
  bool wall_between(const srf_engine::msgs::Point& at);
  // 몸 → at (map) 직선에 정적 지도 벽이 있나  // 지금 화면이 덮은 칸을 갱신하고 그중 가장 큰 점수를 돌려준다
  // 지도에 가는 대상을 target_object 마커 (자홍 — 카메라 LOCK 과 같은 색) 로 보인다. at 이 없으면 지운다
  void show_target(const std::optional<srf_engine::msgs::Point>& at, const std::string& name = "");  // 가는 대상의 종류 — 가는 길 영상 추적은 이 종류만 잡는다 (옆 다른 물품으로 갈아타 오갔다)   // 대상에 가는 동안 RealSense 로 잰 그 물체 자리 (map) — lock on 이 마커 대신 여기서 시작한다  // lock on 이 멀다고 돌려준 그 물체 자리 (map) — pick() 이 cell 경로로 간다
  // 미션 단계 (recycle/status 의 phase · target): 탐색 → 대상 (마커로 고른 것으로 간다) → lockon (서서 보고 눈으로 붙든다) → 집기 → 넣기 → 귀환
  std::string phase_, phase_target_;
  void set_phase(const std::string& phase, const std::string& target = "");
  void beep(const std::string& sound);  // buzzer/play — robot_status 가 OpenCR 부저로 (mission_* 멜로디)
  std::string delivered_category_;  // collect 가 넣은 통 종류
  std::map<std::string, int> tries_;  // 종류 → 잇달아 못 집은 횟수 (다가가는 쪽 · 높이를 바꾼다)
  std::mt19937 rng_{20261207};  // 다시 집을 때 다가가는 방향을 흔든다 (씨앗 고정 — 재현)
  std::set<std::string> paused_;      // 이 탐색 점에서는 쉬는 종류 (kMaxTries 번 못 집었다)
  std::string last_candidates_;            // 진단 로그: 후보가 바뀔 때만
  std::atomic<int> generation_{0};         // 새 명령·중지마다 +1 → 하던 run 은 멈춘다
  std::atomic<int> active_{0};             // 돌고 있는 run 수
  std::atomic<bool> closing_{false};
  std::thread boot_;                       // 켜질 때 · OpenCR 가 다시 켜질 때 팔 수납 (자세 스킬 stow)
};

}  // namespace rl_recycling
