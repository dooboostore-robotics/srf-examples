// 책상 위 물건 사이로 팔을 뻗는 채점: 손목 D435 (시뮬 깊이) 로 만든 지도로 계획하고, MuJoCo 에서 실제로 움직여 닿은 것을 센다.
//   arm_planning_trial --urdf FILE.urdf --srdf FILE.srdf --packages 이름=폴더,이름=폴더 [--from 1000] [--scenes 10] [--goals 4] [--device cpu] [--shots DIR]
//   … --approach 0     켠 자리에서 바로 둘러본 뒤의 표 (켬 → 둘러보기 → 목표). 4000 – 4035 는 0 m, 4000 – 4017 은 0.3 · 0.6 m 도
//   … --why 0.1,0.2,0.4   표 대신 real 이 왜 거절하나: 목표 자세를 막은 물체 칸이 참 물체에서 얼마나 먼지, 그리고 mask_shadow 를 그 값으로 두면 · 가짜 칸을 지우면 어떻게 되나 (움직이지 않는다)
//     거절된 목표는 관절값 (pose 줄) 과, 같은 손끝 자리에서 팔꿈치나 숙인 각만 바꾸면 되는지 (tip 줄: 바꾼 각 (도, 0 = 팔꿈치만) · 진짜로 닿나 · 그 관절값) 도 적는다
//   … --self           지도 없이 같은 목표들의 제 몸만: 관절값과, 틈을 4 mm · 지금 설정 · 0 으로 볼 때 막는 쌍. touch 줄은 진짜 닿아서 목표가 못 된 자세다 (measure/self_gap.py 가 메시에서 진짜 틈을 잰다)
//   … --pieces         smallest_piece 가 진짜 물건을 지우는지: piece 줄 (drive = 다가온 뒤 · look = 둘러본 뒤 · 물건 · 어깨에서 거리 · 물건의 칸 수, 끔 · 켬 · 맺힌 깊이 점 · 책상에서 높이), false 줄 (가짜 칸 수), hit 줄 (지워진 물건 둘레의 목표 · 간 수 · 닿은 수, 끔 · 켬)
//   … --grasp [--floor]  둘러본 뒤 물건마다 (물리 없이, 자리는 참): 지도 넷 (real · smallest_piece · 가짜 칸을 지운 no_false · 번짐까지 지운 no_bleed) 과 옆 · 위로 0 · 2 · 3 cm 키운 allowed_touch_objects 로 다시 물어 무엇이 막는지 가른다
//     grasp 줄: 물건 가운데로 숙인 각마다 — 됐나 · 목표 자세의 참 틈 (팔 ↔ 그 물건, 온몸 ↔ 나머지, mm) · 간 길의 같은 틈
//     pick 줄: 앱의 집기 (app, 지도 없이 위 8 cm → 내려가기) 와 계획으로 하는 같은 집기 (plan) — 높이 · 됐나 · 손목 각 둘 · 위로 가는 길의 참 틈 (팔 ↔ 그 물건, 손가락 ↔ 그 물건, 온몸 ↔ 나머지) · 내려가는 길의 참 틈 (팔 ↔ 그 물건, 온몸 ↔ 나머지). 0 이하면 닿았다
//   … --nodes configs/sim.yaml [--from 1] [--goals 4]   표 대신 노드 그대로 한 번 (서비스 · 액션 · 실제 시간), 0 = 다 됐다
//
// 돌려 보기 전에 정했다 (2026-12-23). 시범은 seed 1 – 20, 표는 2000 부터 (1000 부터 22 장면을 돌리다 제 몸 닿음 1 번을 보고 멈춰, 제 몸 틈 4 mm 를 넣고 새 장면으로 다시 했다).
//   2000 – 2107 의 결과를 보고 link4 ↔ wrist_bracket 쌍만 틈을 0 으로 했다 (안 닿고 갈 수 있는 목표 27 개를 막았다). 그래서 3000 – 3107 로 다시 쟀다 (sim 에 제 몸 닿음이 한 번이라도 나오면 되돌리기로 하고: 0 번이었다). real 을 바꾼 뒤의 표는 4000 – 4107:
//   장면: 로봇 앞의 낮은 책상 (윗면 6 – 12 cm) 에 상자 · 캔 3 – 6 개, seed 마다 자리 · 크기가 다르다. 로봇은 서 있다 (진실 자세 — 위치 추정 오차 없음).
//   지도: 1.2 m 를 다가오며 본 것 + 둘러보기 (팔 모양은 주행 자세, 카메라 숙임 59 · 30 · 0 · −30 · −60°, joint1 ±90° 를 15° 마다). 둘러보기도 물리로 움직이고, 움직이는 동안도 0.2 s 마다 쌓고, 본 물체에 닿는 자세는 건너뛴다.
//   목표: 손끝이 책상 위 2 cm – 가장 높은 물체 높이, 진실로 물체에서 2 cm 넘게 떨어지고 제 몸에 안 닿고, 진실을 다 아는 RRTConnect (여유 0) 가 길을 찾는 관절 자세. 세 방법에 같은 목표를 준다.
//         반은 곧게 (관절 공간) 가도 되는 것, 반은 곧게 가면 진실로 닿아서 돌아가야 하는 것 (장면에 없으면 모자란 채로 둔다).
//   방법: now = 지금 쓰는 CartesianPlanner (지도를 안 본다) · sim = RRTConnect + 몸이 지나온 곳은 빈 것 + 여유 1 cm + 떠 있는 조각 버리기 (configs/sim.yaml) · real = 같은데 조각을 안 버린다 (configs/real.yaml)
//         real 은 셋으로: real_start = 켠 직후 (선 자리에서 2 s 본 것 · 지나온 곳은 지금 몸뿐) · real_drive = 1.2 m 다가온 뒤 · real = 둘러본 뒤. (3107 까지의 real 은 못 본 곳이 모두 막힘이었다)
//   위험 (risk 줄): 둘러보고 위의 목표들을 다녀온 뒤에 몸이 지나온 자리에 캔 하나를 놓는다 (둘러보기만으로는 팔이 높이 지나가 책상 위 캔의 자리에 거의 안 든다). 선 자세의 카메라에 닿는 점을 함께 적는다: 20 점 미만이면 여기서는 못 보는 자리, 넘으면 "아직 안 본 사이" 의 것 (보면 피한다). 참을 다 알면 안 닿고 갈 수 있는 목표로만 가서, 그 캔에 닿은 횟수를 센다
//   허공 (air 줄): 카메라는 못 봤고 몸만 지나온 칸 (swept_free 가 새로 여는 것) 과, 견줄 것으로 카메라가 비었다고 본 지나온 칸가운데 어깨 (link2) 에서 40 cm 안의 것을 20 개씩 뽑아 캔을 거기 둔 셈 치고 real 의 길이 지나는지 센다 (물리 없이 모양만; 손 · 줄처럼 떠 있는 것; 겹침 · 1 cm 안)
//   쓰임 (use 줄): real 이 낸 길 하나가 "몸만 지나온 칸" 을 몇 개나 지나나 (지금 몸이 차지한 칸은 뺀다)
//   잊기 (forget 줄, 짝수 seed): 둘러본 직후에, 지나온 지 0 (지금 몸만 남는다) · 10 · 30 · 120 s 넘은 칸을 잊으면 계획이 얼마나 되나 (움직이지 않는다)
//   시범 (1 – 20) 을 보고 바꾼 것 (표를 돌리기 전): 움직이는 동안도 쌓기 · 떠 있는 10 칸 미만 조각 버리기 (sim 만) · 길을 보는 간격 0.02 → 0.01 rad
//   닿음 = 움직이는 동안과 멈춘 뒤 0.5 s 에 MuJoCo 가 낸 접촉 가운데 팔 링크 (link1 – 5 · 손목 · 카메라 · 그리퍼) 와 로봇이 아닌 것. 제 몸끼리는 MuJoCo 가 안 부딪히게 해서 ArmCollision 으로 따로 (시작 자세의 쌍은 뺀다).
//   성공 = 안 닿고, 끝에서 관절이 모두 목표의 0.05 rad 안. 못 찾음 = 계획이 실패 (까닭을 적는다). 계획 시간 = 지도 읽기 + 장면 + 찾기, 제한 5 s
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <thread>

#include <QImage>

#include "measure/arm_view.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_engine/action.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_manipulation/nodes/move_group_node.hpp"
#include "srf_manipulation/nodes/moveit_executor_node.hpp"
#include "srf_manipulation/nodes/moveit_planner_node.hpp"
#include "srf_manipulation/planners/planner_manager.hpp"
#include "srf_manipulation/planning_scene.hpp"
#include "srf_point_cloud_reconstruction/cloud_io.hpp"
#include "srf_point_cloud_reconstruction/esdf.hpp"
#include "srf_point_cloud_reconstruction/nodes/esdf_node.hpp"
#include "srf_point_cloud_reconstruction/tsdf_map.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/config/object_config.hpp"
#include "srf_simulator/render/gpu_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robots/arm_collision.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"

namespace {
using namespace arm_planning;
namespace recon = srf_point_cloud_reconstruction;
namespace manip = srf_manipulation;
namespace msgs = srf_engine::msgs;
using Clock = std::chrono::steady_clock;
using Robot = srf_simulator::robots::ArmRobot;
using srf_simulator::Solid;
constexpr double kDt = 0.005, kGrip = 0.01, kDeskX = 0.11, kDeskDepth = 0.45, kDeskWidth = 0.9;
constexpr Joints kLower{-M_PI, -M_PI, -M_PI, -1.79}, kUpper{M_PI, M_PI, M_PI, 2.04};  // 분리수거 앱의 kArmLower · kArmUpper 와 같게 (사용자 2026-12-10)
constexpr Joints kStow{-0.0614, -2.0747, 1.5248, 0.6427};  // 수납 (poses/manipulator.json): 순정 한계 밖이다. 홀수 씨는 여기서, 짝수 씨는 주행 자세 (kCruise) 에서 시작한다

constexpr double kCanDiameter = 0.0525, kCanHeight = 0.133, kCrushedCanHeight = 0.110;  // coca_cola_can.yaml · coca_cola_can_crushed.yaml
std::unique_ptr<Solid> make_object(const std::string& name, unsigned seed) {
  static std::map<std::string, srf_simulator::ObjectConfig> files;
  auto found = files.find(name);
  if (found == files.end()) found = files.emplace(name, srf_simulator::ObjectConfig::load("package://srf_simulator/objects/" + name + ".yaml", srf_simulator::with_simulator_package({}))).first;
  auto config = found->second;
  config.seed = srf_simulator::Seed{seed};
  return std::make_unique<Solid>(config);
}
std::unique_ptr<Solid> make_can(bool crushed, unsigned seed) { return make_object(crushed ? "coca_cola_can_crushed" : "coca_cola_can", seed); }
// 골판지 상자: 크기가 시험마다 달라 물건 파일을 못 쓴다
std::unique_ptr<Solid> make_carton_box(const std::array<double, 3>& half) {
  return std::make_unique<Solid>(std::vector{srf_simulator::box(0, 0, half[0], half[1], 0, 2 * half[2], {1.0, 1.0, 1.0}).with({"cardboard_plain", 0.12, 0.05})}, 0.15);
}
std::unique_ptr<Robot> make_robot(unsigned seed, const std::string& urdf, const std::string& srdf) {
  auto config = srf_simulator::RobotConfig::load("package://srf_simulator/robots/turtlebot3_manipulation_robot.yaml", srf_simulator::with_simulator_package({}));
  config.arm->srdf = srdf;
  return std::make_unique<Robot>(config, urdf, false, seed);
}

double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

struct Shape {  // 진실의 모양: 상자 (half) · 원기둥 (half[0] = 반지름, half[2] = 반 높이). 물체 바닥 가운데가 원점
  Solid* object = nullptr;
  bool round = false;
  std::array<double, 3> half{};
  msgs::Transform from_world{};  // 자리를 잡을 때 place 로 — 점마다 뒤집으면 느리다
  void place() { from_world = srf_engine::math::inverse(msgs::Transform{{object->pose.x, object->pose.y, object->z}, {object->orientation[1], object->orientation[2], object->orientation[3], object->orientation[0]}}); }
  [[nodiscard]] double distance(const std::array<double, 3>& p) const {  // 안이면 0 이하
    const auto q = srf_engine::math::apply(from_world, msgs::Vector3{p[0], p[1], p[2]});
    const double z = std::abs(q.z - half[2]) - half[2];
    if (round) return std::max(z, std::hypot(q.x, q.y) - half[0]) <= 0 ? std::max(z, std::hypot(q.x, q.y) - half[0]) : std::hypot(std::max(z, 0.0), std::max(std::hypot(q.x, q.y) - half[0], 0.0));
    const double x = std::abs(q.x) - half[0], y = std::abs(q.y) - half[1], most = std::max({x, y, z});
    return most <= 0 ? most : std::hypot(std::max(x, 0.0), std::max(y, 0.0), std::max(z, 0.0));
  }
};

struct Setup {
  srf_simulator::World world;
  Robot* robot = nullptr;
  double desk_top = 0.0, tallest = 0.0;
  std::vector<Shape> shapes;
  Shape spare;  // 위험을 잴 때 나중에 놓는 캔 (그때까지는 방 구석에)
  [[nodiscard]] double distance(const std::array<double, 3>& p) const {  // 책상 · 바닥 · 물체까지
    const double dx = std::max({kDeskX - p[0], p[0] - kDeskX - kDeskDepth, 0.0}), dy = std::max(std::abs(p[1]) - kDeskWidth / 2, 0.0), dz = p[2] - desk_top;
    double d = std::min(p[2], dz > 0 ? std::hypot(dx, dy, dz) : dx > 0 || dy > 0 ? std::hypot(dx, dy) : dz);
    for (const auto& s : shapes) d = std::min(d, s.distance(p));
    return d;
  }
  void step() { world.step(kDt); }
};

struct Motion {
  std::set<std::string> touched;  // "링크 → 물체"
  double deepest = 0.0, lag = 0.0;  // 가장 깊은 접촉 (m) · 명령과 실제 관절의 가장 큰 차이 (rad)
  bool self = false;
  std::set<std::string> self_by;  // 닿은 제 몸의 쌍
  Joints end{};
};

class Trial {
 public:
  Trial(std::string urdf, std::string srdf, const std::map<std::string, std::string>& packages, std::string device, std::vector<double> shadows)
      : urdf_(std::move(urdf)), srdf_(std::move(srdf)), packages_(packages), device_(std::move(device)), shadows_(std::move(shadows)), mesh_(urdf_), self_(urdf_, srdf_), node_(context_, "trial") {
    std::stringstream u, s;
    u << std::ifstream(urdf_).rdbuf(), s << std::ifstream(srdf_).rdbuf();
    const auto parsed = srf_engine::parse_urdf(u.str());
    std::string warnings;
    body_ = std::make_shared<const manip::RobotBody>(parsed, packages, s.str(), names_, warnings, manip::SelfPadding{0.004, {{{"link4", "wrist_bracket"}, 0.0}}});  // configs/sim.yaml
    if (!warnings.empty()) throw std::runtime_error(warnings);
    std::string error;
    auto chain = manip::ArmChain::from_urdf(parsed, "base_link", "end_effector_link", names_, error);
    if (!chain) throw std::runtime_error(error);
    chain_ = *chain, chain_.lower = kLower, chain_.upper = kUpper;
    mesh_.hide_link("end_effector_link");
    for (const char* type : {"srf_moveit/CartesianPlanner", "srf_moveit/JointSpacePlanner", "srf_moveit/RRTConnectPlanner"}) {
      planners_[type] = manip::builtin_planners().create(type);
      planners_[type]->initialize(node_, "planner", chain_, {});
    }
    for (const bool rrt_seed : {true, false}) {
      manip::PlanOptions options;
      options.device = device_, options.rrt_seed = rrt_seed;
      auto& planner = planners_[rrt_seed ? "opt" : "opt_free"];
      planner = manip::builtin_planners().create("srf_moveit/TrajOptPlanner"), planner->initialize(node_, "planner", chain_, options);
    }
  }

  void run(unsigned seed, int goals, const std::string& shots);
  bool run_nodes(unsigned seed, int goals, const std::string& config);
  void run_self(unsigned seed, int goals);
  void run_pieces(unsigned seed, int goals);

  bool grasp = false;            // --grasp: 물건마다 집는 자세로 (grasp 줄) · 앱의 집기 차례와 견주기 (pick 줄)
  bool on_floor = false;         // --floor: 책상 없이 바닥에 놓는다 (앱이 집는 자리)
  bool explain_refused = false;  // --explain: 거절된 목표마다 why · pose · tip 줄 (--why 는 mask_shadow 도 겹쳐 본다. 찍은 것을 모두 들고 있어 메모리를 많이 쓴다)
  bool compare = false;   // --compare: 시뮬 설정에서 RRT 만 (sim) · 최적화 (opt) · RRT 씨 없는 최적화 (opt_free), 그리고 목표의 숙인 각을 15 도까지 허락한 것 (sim_15 · real_15) 을 같은 목표에. way 줄: 움직이는 시간 · 저크 (평균 제곱근 · 최대) · 가장 가까운 물체 (mm, 60 까지)
  double approach = 1.2;  // --approach: 둘러보기 전에 이만큼 달려온다 (0 = 켠 자리에서 바로 둘러본다)

 private:
  std::unique_ptr<Setup> make(std::mt19937& rng, unsigned seed);
  Joints home_ = kCruise;  // 이 장면의 시작 자세
  [[nodiscard]] std::vector<double> values(const Joints& q, double grip = kGrip) const {
    auto v = body_->values({{"gripper_left_joint", grip}, {"gripper_right_joint", grip}});
    body_->set_arm(v, q);
    return v;
  }
  [[nodiscard]] static msgs::Transform base_of(const Setup& s) { return {{s.robot->pose.x, s.robot->pose.y, 0.0}, srf_engine::math::from_yaw(s.robot->pose.theta)}; }
  [[nodiscard]] static Joints joints_of(const Setup& s) {
    const auto j = s.robot->joint_positions();
    return {j.at("joint1"), j.at("joint2"), j.at("joint3"), j.at("joint4")};
  }
  void command(Setup& s, const Joints& q) const { s.robot->set_controller_arm_target({q[0], q[1], q[2], q[3], kGrip}); }
  [[nodiscard]] std::set<std::string> self_pairs(const Joints& q) const {
    std::set<std::string> out;
    for (const auto& c : self_.contacts(names(q)))
      if (c.b != "floor") out.insert(c.a + "/" + c.b);
    return out;
  }
  // 진실로 팔 겉면이 margin 안에 드나 (메시 그대로)
  [[nodiscard]] bool truly_near(const Setup& s, const Joints& q, double margin) const {
    return !body_->each(body_->place(base_of(s), values(q)), true, [&](const std::array<double, 3>& p, std::size_t) { return s.distance(p) > margin; },
                        [&](const std::array<double, 3>& p) { return s.distance(p) > margin + manip::RobotBody::kGroupRadius; });
  }
  void read_contacts(Setup& s, Motion& m) const;
  Motion execute(Setup& s, const manip::Trajectory& t, const std::function<void(double)>& watch = {});
  void shoot(Setup& s, recon::TsdfMap& map, manip::SweptCells& swept, const msgs::Pose2D& base, const Joints& q);
  void sweep(manip::SweptCells& swept, const msgs::Transform& base, const Joints& q) const {
    body_->each(body_->place(base, values(q)), false, [&](const std::array<double, 3>& p, std::size_t) { return swept.add(p), true; });
  }
  [[nodiscard]] manip::PlanningScene::Map box(const Setup& s, const recon::TsdfMap& map, bool drop) const;
  [[nodiscard]] manip::PlanningScene scene(const Setup& s, const manip::PlanningScene::Map& cells, const manip::SweptCells& swept, manip::PlanningScene::Unseen unseen) const;
  using Views = std::vector<std::pair<std::string, manip::PlanningScene::Map>>;
  void explain(const Setup& s, unsigned seed, int goal_number, const Joints& start, const Joints& goal, const manip::SweptCells& swept, const Views& views);
  manip::PlanningResult plan(const std::string& planner, const Joints& from, const Joints& to, const std::function<std::string(const Joints&)>& why, const manip::PlanningScene* scene = nullptr) {
    manip::PlanningRequest r;
    r.start = from, r.goal = to, r.why_invalid = why, r.scene = scene;
    return planners_.at(planner)->plan(r);
  }
  void picture(const Setup& s, const std::string& file, const std::vector<std::array<double, 3>>& trail) const;
  void print_way(const Setup& s, unsigned seed, int goal_number, const std::string& method, const manip::Trajectory& way) const;

  std::string urdf_, srdf_;
  std::map<std::string, std::string> packages_;
  std::string device_;
  std::vector<double> shadows_;                          // --why
  std::vector<Look> shots_;      // --why: 찍은 것 모두 — 지도는 하나씩 다시 쌓는다 (한꺼번에 두면 GPU 메모리가 모자란다)
  const std::vector<std::string> names_{"joint1", "joint2", "joint3", "joint4"};
  render::RobotMesh mesh_;
  srf_simulator::robots::ArmCollision self_;
  srf_engine::Context context_;
  srf_engine::Node node_;
  std::shared_ptr<const manip::RobotBody> body_;
  manip::ArmChain chain_;
  std::map<std::string, std::unique_ptr<manip::MoveItPlannerPlugin>> planners_;
  std::mt19937 noise_;
  realsense_srf::sim::HeldNoise held_;
  double stamp_ = 0.0;
  std::vector<long>* counted_ = nullptr;  // --pieces: 물건마다 맺힌 깊이 점
};

std::unique_ptr<Setup> Trial::make(std::mt19937& rng, unsigned seed) {
  const auto random = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  home_ = seed % 2 != 0 ? kStow : kCruise;
  auto s = std::make_unique<Setup>();
  s->world.enable_physics();
  s->desk_top = random(0.06, 0.12);
  if (on_floor) s->desk_top = 0.0;
  // 방 (센서만 본다) · 책상
  std::vector<srf_simulator::SolidPart> room{srf_simulator::box(0, 0, 2.5, 2.5, 2.4, 0.1, {0.9, 0.9, 0.9}, false)};
  for (const double side : {-1.0, 1.0}) room.push_back(srf_simulator::box(side * 2.5, 0, 0.05, 2.5, 0, 2.4, {0.85, 0.85, 0.8}, false)), room.push_back(srf_simulator::box(0, side * 2.5, 2.5, 0.05, 0, 2.4, {0.8, 0.85, 0.85}, false));
  s->world.add(std::make_unique<Solid>(room, 0.0));
  if (!on_floor) s->world.add(std::make_unique<Solid>(std::vector{srf_simulator::box(kDeskDepth / 2, 0, kDeskDepth / 2, kDeskWidth / 2, 0, s->desk_top, {0.72, 0.55, 0.38})}, 0.0), msgs::Pose2D{kDeskX, 0, 0});
  auto robot = make_robot(seed, urdf_, srdf_);
  s->robot = robot.get();
  s->world.add(std::move(robot), msgs::Pose2D{});
  s->robot->set_manual_arm(false);
  struct Spot { double x, y, yaw, reach; };
  std::vector<Spot> spots;
  const int count = 3 + static_cast<int>(rng() % 4);
  for (int tries = 0; static_cast<int>(spots.size()) < count && tries < 400; ++tries) {
    Shape shape;
    std::unique_ptr<Solid> object;
    const unsigned look = rng();
    if (random(0, 1) < 0.35) {
      shape.round = true, shape.half = {kCanDiameter / 2, 0, kCanHeight / 2};
      object = make_can(false, look);
    } else {
      shape.half = {random(0.02, 0.06), random(0.02, 0.04), random(0.04, 0.11)};
      object = make_carton_box(shape.half);
    }
    const Spot at{random(0.14, 0.36), random(-0.30, 0.30), random(-1.57, 1.57), shape.round ? shape.half[0] : std::hypot(shape.half[0], shape.half[1])};
    if (at.x - at.reach < kDeskX + 0.005) continue;
    if (std::any_of(spots.begin(), spots.end(), [&](const Spot& o) { return std::hypot(o.x - at.x, o.y - at.y) < o.reach + at.reach + 0.01; })) continue;
    // 시작 자세의 팔에서 3 cm 넘게
    object->pose = {at.x, at.y, at.yaw}, object->z = s->desk_top, object->orientation = {std::cos(at.yaw / 2), 0, 0, std::sin(at.yaw / 2)};
    shape.object = object.get(), shape.place();
    if (!body_->each(body_->place({}, values(home_)), true, [&](const std::array<double, 3>& p, std::size_t) { return shape.distance(p) > 0.03; })) continue;
    spots.push_back(at), s->shapes.push_back(shape), s->tallest = std::max(s->tallest, s->desk_top + 2 * shape.half[2]);
    s->world.add(std::move(object), msgs::Pose2D{1.0 + 0.4 * static_cast<double>(spots.size()), 1.5, 0});
  }
  auto can = make_can(false, 1);
  s->spare.round = true, s->spare.half = {kCanDiameter / 2, 0, kCanHeight / 2}, s->spare.object = can.get();
  s->world.add(std::move(can), msgs::Pose2D{1.0, -1.5, 0});
  s->step();
  for (std::size_t i = 0; i < spots.size(); ++i) s->shapes[i].object->move_to({spots[i].x, spots[i].y, spots[i].yaw}, s->desk_top), s->shapes[i].place();
  // 팔을 시작 자세에
  auto* physics = s->world.physics();
  for (std::size_t k = 0; k < 4; ++k) physics->data()->qpos[physics->model()->jnt_qposadr[physics->joint(names_[k])]] = home_[k];
  mj_forward(physics->model(), physics->data());
  s->robot->sync(*physics);
  s->robot->set_arm_torque(false), s->step(), s->robot->set_arm_torque(true);
  command(*s, home_);
  for (int i = 0; i < 200; ++i) s->step();
  return s;
}

void Trial::read_contacts(Setup& s, Motion& m) const {
  static const std::set<std::string> arm{"link1", "link2", "link3", "link4", "link5", "wrist_bracket", "camera_link", "gripper_left_link", "gripper_right_link"};
  const auto* physics = s.world.physics();
  const auto* model = physics->model();
  const auto* d = physics->data();
  for (int c = 0; c < d->ncon; ++c) {
    const auto& con = d->contact[c];
    if (con.geom[0] < 0 || con.geom[1] < 0 || con.dist >= 0.0) continue;
    const auto name = [&](int side) { const char* n = mj_id2name(model, mjOBJ_BODY, model->geom_bodyid[con.geom[side]]); return std::string(n != nullptr ? n : "?"); };
    const std::string a = name(0), b = name(1);
    if (arm.count(a) == arm.count(b)) continue;
    m.touched.insert(arm.count(a) != 0 ? a + ">" + b : b + ">" + a);
    m.deepest = std::max(m.deepest, -con.dist);
  }
}

Motion Trial::execute(Setup& s, const manip::Trajectory& t, const std::function<void(double)>& watch) {
  Motion m;
  const auto before = self_pairs(joints_of(s));
  std::size_t at = 0;
  int tick = 0;
  for (double time = 0.0; time < t.duration + 0.5; time += kDt, ++tick) {
    while (at + 1 < t.points.size() && t.points[at + 1].time <= time) ++at;
    Joints q = t.points[at].position;
    if (at + 1 < t.points.size()) {
      const double r = (time - t.points[at].time) / (t.points[at + 1].time - t.points[at].time);
      for (std::size_t k = 0; k < 4; ++k) q[k] += (t.points[at + 1].position[k] - q[k]) * r;
    }
    command(s, q), s.step(), read_contacts(s, m);
    const Joints real = joints_of(s);
    for (std::size_t k = 0; k < 4; ++k) m.lag = std::max(m.lag, std::abs(real[k] - q[k]));
    if (tick % 10 == 0 && !m.self)
      for (const auto& p : self_pairs(real))
        if (before.count(p) == 0) m.self = true, m.self_by.insert(p);
    if (watch) watch(time);
  }
  m.end = joints_of(s);
  return m;
}

void Trial::shoot(Setup& s, recon::TsdfMap& map, manip::SweptCells& swept, const msgs::Pose2D& base, const Joints& q) {
  static const auto model = realsense_srf::sim::DepthModel::d435();
  Scene view;
  render::add_basic_world_instances(s.world, view.instances);
  auto shot = look(mesh_, model, view, base, q, noise_, held_);
  map.integrate(shot.points, {}, shot.map_from_camera, stamp_ += 0.2);
  if (counted_ != nullptr)
    for (const auto& p : shot.points) {
      const auto q = srf_engine::math::apply(shot.map_from_camera, msgs::Vector3{p[0], p[1], p[2]});
      for (std::size_t o = 0; o < s.shapes.size(); ++o) (*counted_)[o] += q.z > s.desk_top + 0.02 && s.shapes[o].distance({q.x, q.y, q.z}) <= 0.015;
    }
  if (!shadows_.empty()) shots_.push_back(std::move(shot));
  sweep(swept, {{base.x, base.y, 0.0}, srf_engine::math::from_yaw(base.theta)}, q);
}

manip::PlanningScene::Map Trial::box(const Setup& s, const recon::TsdfMap& map, bool drop) const {
  const auto shoulder = srf_engine::math::apply(base_of(s), msgs::Vector3{kShoulderX, 0.0, kShoulderZ});
  manip::PlanningScene::Map box;
  box.voxel_size = kVoxel;
  const std::array<double, 3> low{shoulder.x - kReach, shoulder.y - kReach, -0.03}, high{shoulder.x + kReach, shoulder.y + kReach, shoulder.z + kReach};
  for (std::size_t k = 0; k < 3; ++k) box.low[k] = static_cast<int>(std::floor(low[k] / kVoxel)), box.size[k] = static_cast<int>(std::ceil(high[k] / kVoxel)) - box.low[k];
  auto cells = recon::label_cells(map, {box.low, box.size}, 2.0F);
  if (drop) recon::drop_floating(cells, box.size, 10);  // sim.yaml 의 smallest_piece — real.yaml 에는 없다
  for (const auto c : cells)
    box.cells.push_back(c == recon::EsdfCell::kOccupied ? manip::PlanningScene::Cell::kOccupied : c == recon::EsdfCell::kFree ? manip::PlanningScene::Cell::kFree : manip::PlanningScene::Cell::kUnseen);
  return box;
}

manip::PlanningScene Trial::scene(const Setup& s, const manip::PlanningScene::Map& cells, const manip::SweptCells& swept, manip::PlanningScene::Unseen unseen) const {
  return {body_, cells, swept, base_of(s), values(joints_of(s)), unseen, 0.01};
}

// 칸 가운데 (m)
std::array<double, 3> middle(const manip::PlanningScene::Map& m, std::size_t i) {
  const std::size_t nx = static_cast<std::size_t>(m.size[0]), ny = static_cast<std::size_t>(m.size[1]);
  return {(m.low[0] + static_cast<int>(i % nx) + 0.5) * m.voxel_size, (m.low[1] + static_cast<int>(i / nx % ny) + 0.5) * m.voxel_size, (m.low[2] + static_cast<int>(i / nx / ny) + 0.5) * m.voxel_size};
}

// 몸이 지나온 칸과 둘레 1 칸 (PlanningScene 의 swept_free 처럼)
std::vector<std::uint8_t> passed_cells(const manip::PlanningScene::Map& m, const manip::SweptCells& swept) {
  std::vector<std::uint8_t> out(m.cells.size(), 0);
  swept.each([&](const std::array<int, 3>& c) {
    for (int k = 0; k < 27; ++k) {
      const int x = c[0] - m.low[0] + k % 3 - 1, y = c[1] - m.low[1] + k / 3 % 3 - 1, z = c[2] - m.low[2] + k / 9 - 1;
      if (x >= 0 && y >= 0 && z >= 0 && x < m.size[0] && y < m.size[1] && z < m.size[2]) out[static_cast<std::size_t>(x) + static_cast<std::size_t>(m.size[0]) * (static_cast<std::size_t>(y) + static_cast<std::size_t>(m.size[1]) * static_cast<std::size_t>(z))] = 1;
    }
  });
  return out;
}

// real 의 계획을 지도마다: 까닭과, 목표 자세의 팔에서 여유 1 칸 안에 든 물체 칸이 참 물체에서 얼마나 먼가
void Trial::explain(const Setup& s, unsigned seed, int goal_number, const Joints& start, const Joints& goal, const manip::SweptCells& swept, const Views& views) {
  for (const auto& [name, map] : views) {
    const manip::PlanningScene view(body_, map, swept, base_of(s), values(start), manip::PlanningScene::Unseen::kSweptFree, 0.01);
    const auto planned = plan("srf_moveit/RRTConnectPlanner", start, goal, [&](const Joints& q) { return view.why_invalid(q); });
    std::set<std::size_t> near;
    body_->each(body_->place(base_of(s), values(goal)), true, [&](const std::array<double, 3>& p, std::size_t) {
      std::array<int, 3> c{};
      for (std::size_t k = 0; k < 3; ++k) c[k] = static_cast<int>(std::floor(p[k] / map.voxel_size)) - map.low[k];
      for (int z = std::max(0, c[2] - 1); z <= std::min(map.size[2] - 1, c[2] + 1); ++z)
        for (int y = std::max(0, c[1] - 1); y <= std::min(map.size[1] - 1, c[1] + 1); ++y)
          for (int x = std::max(0, c[0] - 1); x <= std::min(map.size[0] - 1, c[0] + 1); ++x) {
            const auto i = static_cast<std::size_t>(x) + static_cast<std::size_t>(map.size[0]) * (static_cast<std::size_t>(y) + static_cast<std::size_t>(map.size[1]) * static_cast<std::size_t>(z));
            if (map.cells[i] == manip::PlanningScene::Cell::kOccupied) near.insert(i);
          }
      return true;
    });
    std::vector<double> away;
    for (const auto i : near) away.push_back(1000 * s.distance(middle(map, i)));
    std::sort(away.begin(), away.end());
    std::printf("why\t%u\t%d\t%s\t%d\t%zu\t%.0f\t%.0f\t%.0f\t%s\n", seed, goal_number, name.c_str(), planned.success, away.size(), away.empty() ? 0.0 : away.front(), away.empty() ? 0.0 : away[away.size() / 2], away.empty() ? 0.0 : away.back(), planned.error.c_str());
  }
  // 거절됐으면: 같은 손끝 자리의 다른 자세
  for (const auto& [name, map] : views) {
    if (name != "0" && name != "smallest_piece") continue;
    const manip::PlanningScene view(body_, map, swept, base_of(s), values(start), manip::PlanningScene::Unseen::kSweptFree, 0.01);
    const auto refused = view.why_invalid(goal);
    if (refused.empty()) continue;
    std::printf("pose\t%u\t%d\t%s\t%.4f\t%.4f\t%.4f\t%.4f\t%s\n", seed, goal_number, name.c_str(), goal[0], goal[1], goal[2], goal[3], refused.c_str());
    const auto tip = chain_.tcp(goal);
    const double pitch = chain_.pitch_down(goal);
    const auto start_self = self_pairs(start);
    bool found = false;
    for (int degrees = 0; degrees <= 90 && !found; degrees += 5)
      for (const double sign : {1.0, -1.0})
        for (const Joints& near : {goal, Joints{goal[0], 1.2, -0.9, 0.0}, Joints{goal[0], -1.5, 1.3, 0.0}}) {
          Joints q{};
          std::string error;
          const double wanted = pitch + sign * degrees * M_PI / 180;
          if (found || std::abs(wanted) > 1.5 || !chain_.ik(tip, wanted, near, q, error) || !view.why_invalid(q).empty()) continue;
          if (!plan("srf_moveit/RRTConnectPlanner", start, q, [&](const Joints& j) { return view.why_invalid(j); }).success) continue;
          bool touches = truly_near(s, q, 0.0);
          for (const auto& p : self_pairs(q)) touches = touches || start_self.count(p) == 0;
          std::printf("tip\t%u\t%d\t%s\t%.0f\t%d\t%.4f\t%.4f\t%.4f\t%.4f\n", seed, goal_number, name.c_str(), sign * degrees, touches, q[0], q[1], q[2], q[3]);
          found = true;
        }
    if (!found) std::printf("tip\t%u\t%d\t%s\tnone\n", seed, goal_number, name.c_str());
  }
  std::fflush(stdout);
}

// smallest_piece 가 진짜 물체도 지우나: 물건 셋을 어깨에서 세 거리에 하나씩 놓고 (다른 물건은 없다) 물리 없이 둘러본 지도에서 센다
void Trial::run_pieces(unsigned seed, int goals) {
  std::mt19937 rng(seed);
  const auto random = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  noise_.seed(seed * 7U + 1U), held_ = {}, stamp_ = 0.0;
  Setup s;
  s.desk_top = random(0.06, 0.12);
  std::vector<srf_simulator::SolidPart> room{srf_simulator::box(0, 0, 2.5, 2.5, 2.4, 0.1, {0.9, 0.9, 0.9}, false)};
  for (const double side : {-1.0, 1.0}) room.push_back(srf_simulator::box(side * 2.5, 0, 0.05, 2.5, 0, 2.4, {0.85, 0.85, 0.8}, false)), room.push_back(srf_simulator::box(0, side * 2.5, 2.5, 0.05, 0, 2.4, {0.8, 0.85, 0.85}, false));
  s.world.add(std::make_unique<Solid>(room, 0.0));
  s.world.add(std::make_unique<Solid>(std::vector{srf_simulator::box(kDeskDepth / 2, 0, kDeskDepth / 2, kDeskWidth / 2, 0, s.desk_top, {0.72, 0.55, 0.38})}, 0.0), msgs::Pose2D{kDeskX, 0, 0});
  auto robot = make_robot(seed, urdf_, srdf_);
  s.robot = robot.get();
  s.world.add(std::move(robot), msgs::Pose2D{});
  static const std::array<const char*, 12> kinds{"캔", "찌그러진 캔", "우유곽", "찌그러진 우유곽", "상자 모서리", "봉 5 mm 세움", "봉 5 mm 떠 있음", "봉 10 mm 떠 있음", "2 cm 토막 떠 있음", "봉 3 mm 떠 있음", "봉 5 mm 길이 5 cm 떠 있음", "1 cm 토막 떠 있음"};
  std::vector<std::pair<int, double>> put;  // 종류 · 어깨에서 거리
  for (int bin = 0; bin < 3; ++bin) {
    const int kind = static_cast<int>((seed + 4U * static_cast<unsigned>(bin)) % 12U);
    const unsigned look = rng();
    Shape shape;
    std::unique_ptr<Solid> object;
    if (kind < 2) {
      shape.round = true, shape.half = {kCanDiameter / 2, 0, (kind == 0 ? kCanHeight : kCrushedCanHeight) / 2};
      object = make_can(kind == 1, look);
    } else if (kind < 4) {
      object = make_object(kind == 3 ? "emong_carton_choco_crushed" : "emong_carton_choco", look);
      const auto config = object->config();
      for (const auto& [name, part] : config.shape(look).parts)
        if (part.collides) shape.half = {part.a, part.b, part.height / 2};
    } else if (kind == 4) {
      shape.half = {0.04, 0.04, 0.05};
      object = make_carton_box(shape.half);
    } else {
      shape.half = kind == 5 ? std::array<double, 3>{0.0025, 0.0025, 0.10} : kind == 6 ? std::array<double, 3>{0.0025, 0.10, 0.0025} : kind == 7 ? std::array<double, 3>{0.005, 0.10, 0.005} : kind == 8 ? std::array<double, 3>{0.01, 0.01, 0.01} : kind == 9 ? std::array<double, 3>{0.0015, 0.10, 0.0015} : kind == 10 ? std::array<double, 3>{0.0025, 0.025, 0.0025} : std::array<double, 3>{0.005, 0.005, 0.005};
      object = std::make_unique<Solid>(std::vector{srf_simulator::box(0, 0, shape.half[0], shape.half[1], 0, 2 * shape.half[2], {0.35, 0.35, 0.38})}, 0.05);  // 무게가 있어야 z 만큼 떠서 그려진다 (물리는 안 돌린다)
    }
    for (int tries = 0; tries < 500; ++tries) {
      const double far = 0.22 + 0.06 * bin + random(0.0, 0.06), side = random(-1.0, 1.0), x = kShoulderX + far * std::cos(side), y = far * std::sin(side);
      const double reach = std::hypot(shape.half[0], shape.half[1]), yaw = kind == 4 ? side + M_PI / 4 : random(-1.57, 1.57);
      if (kind < 6 && x - reach < kDeskX + 0.005) continue;
      object->pose = {x, y, yaw}, object->z = s.desk_top + (kind >= 6 ? random(0.06, 0.18) : 0.0), object->orientation = {std::cos(yaw / 2), 0, 0, std::sin(yaw / 2)};
      shape.object = object.get(), shape.place();
      if (std::any_of(s.shapes.begin(), s.shapes.end(), [&](const Shape& o) { return std::hypot(o.object->pose.x - x, o.object->pose.y - y) < std::hypot(o.half[0], o.half[1]) + o.half[0] + reach + 0.04; })) continue;
      if (!body_->each(body_->place({}, values(kCruise)), true, [&](const std::array<double, 3>& p, std::size_t) { return shape.distance(p) > 0.03; })) continue;
      s.shapes.push_back(shape), put.emplace_back(kind, far);
      s.tallest = std::max(s.tallest, object->z + 2 * shape.half[2]);
      const msgs::Pose2D at{x, y, yaw};
      s.world.add(std::move(object), at);
      break;
    }
  }
  recon::TsdfOptions options;
  options.voxel_size = kVoxel, options.clear_range = 8.0, options.device = device_;
  recon::TsdfMap map(options);
  map.carve_free_space(true);
  manip::SweptCells swept(kVoxel);
  for (int i = 24; i >= 0; --i) shoot(s, map, swept, {-1.2 * i / 24, 0, 0}, kCruise);
  Joints last = kCruise;
  std::vector<long> points(s.shapes.size(), 0);
  const auto measure = [&](const char* stage) {
    using Cell = manip::PlanningScene::Cell;
    const std::array<manip::PlanningScene::Map, 2> maps{box(s, map, false), box(s, map, true)};
    std::array<int, 2> wrong{};
    for (std::size_t m = 0; m < 2; ++m)
      for (std::size_t i = 0; i < maps[m].cells.size(); ++i) wrong[m] += maps[m].cells[i] == Cell::kOccupied && s.distance(middle(maps[m], i)) > 0.02;
    std::printf("false\t%u\t%s\t%d\t%d\n", seed, stage, wrong[0], wrong[1]);
    const auto standing = values(kCruise);
    for (std::size_t o = 0; o < s.shapes.size(); ++o) {
      const auto& shape = s.shapes[o];
      std::array<int, 2> cells{};
      for (std::size_t m = 0; m < 2; ++m)
        for (std::size_t i = 0; i < maps[m].cells.size(); ++i) {
          if (maps[m].cells[i] != Cell::kOccupied) continue;
          const auto p = middle(maps[m], i);
          cells[m] += p[2] > s.desk_top + 0.02 && shape.distance(p) <= 0.015;
        }
      std::printf("piece\t%u\t%s\t%s\t%.3f\t%d\t%d\t%ld\t%.3f\n", seed, stage, kinds[static_cast<std::size_t>(put[o].first)], put[o].second, cells[0], cells[1], points[o], shape.object->z - s.desk_top);
      if (cells[1] >= cells[0] && cells[0] > 0) continue;
      // 지워졌거나 처음부터 안 보였다: 그 물체에서 2 – 10 cm 떨어진 목표로 가면 닿나 (메시 그대로 센 것, 물리는 안 돌린다)
      std::array<int, 2> planned{}, hit{};
      int made = 0;
      for (int tries = 0; made < goals && tries < 20000; ++tries) {
        Joints goal;
        for (std::size_t k = 0; k < 4; ++k) goal[k] = random(k == 0 ? -1.57 : kLower[k], k == 0 ? 1.57 : kUpper[k]);
        const auto tip = mesh_.link_pose("end_effector_link", s.robot->pose, names(goal)).t;
        if (shape.distance({tip.x, tip.y, tip.z}) > 0.10 || truly_near(s, goal, 0.02) || !self_pairs(goal).empty()) continue;
        ++made;
        for (std::size_t m = 0; m < 2; ++m) {
          const manip::PlanningScene view(body_, maps[m], swept, base_of(s), standing, manip::PlanningScene::Unseen::kSweptFree, 0.01);
          const auto way = plan("srf_moveit/RRTConnectPlanner", kCruise, goal, [&](const Joints& q) { return view.why_invalid(q); });
          if (!way.success) continue;
          ++planned[m];
          for (const auto& point : way.trajectory.points)
            if (!body_->each(body_->place(base_of(s), values(point.position)), true, [&](const std::array<double, 3>& p, std::size_t) { return shape.distance(p) > 0.0; })) {
              ++hit[m];
              break;
            }
        }
      }
      std::printf("hit\t%u\t%s\t%s\t%.3f\t%d\t%d\t%d\t%d\t%d\n", seed, stage, kinds[static_cast<std::size_t>(put[o].first)], put[o].second, made, planned[0], hit[0], planned[1], hit[1]);
    }
  };
  counted_ = &points;
  for (int i = 0; i < 10; ++i) shoot(s, map, swept, {}, kCruise);  // 그 자리에서 2 초
  if (!map.lost()) measure("drive");  // 둘러보기 전: 물건이 덜 보였다
  bool right = false;
  for (const double down : {59.0, 30.0, 0.0, -30.0, -60.0}) {
    right = !right;
    for (int k = -6; k <= 6; ++k) {
      const Joints q{(right ? k : -k) * 15.0 * M_PI / 180.0, kCruise[1], kCruise[2], down * M_PI / 180.0 - 0.523598776 - kCruise[1] - kCruise[2]};
      for (const double t : {0.33, 0.67, 1.0, 1.0}) {
        Joints at;
        for (std::size_t j = 0; j < 4; ++j) at[j] = last[j] + (q[j] - last[j]) * t;
        if (!truly_near(s, at, 0.01)) shoot(s, map, swept, {}, at);  // 물건을 뚫는 자세에서는 안 찍는다
      }
      last = q;
    }
  }
  counted_ = nullptr;
  if (map.lost()) return void(std::printf("#seed %u: 지도를 잃었다\n", seed));
  measure("look");
  std::fflush(stdout);
}

void Trial::run_self(unsigned seed, int goals) {
  std::mt19937 rng(seed);
  auto s = make(rng, seed);
  for (int i = 0; i < 100; ++i) s->step();
  const Joints start = joints_of(*s);
  const auto start_self = self_pairs(start);
  static const auto bodies = [this] {
    std::stringstream u, d;
    u << std::ifstream(urdf_).rdbuf(), d << std::ifstream(srdf_).rdbuf();
    std::string warnings;
    const auto robot = srf_engine::parse_urdf(u.str());
    return std::array<std::shared_ptr<const manip::RobotBody>, 3>{std::make_shared<const manip::RobotBody>(robot, packages_, d.str(), names_, warnings, manip::SelfPadding{0.004, {}}), body_, std::make_shared<const manip::RobotBody>(robot, packages_, d.str(), names_, warnings, manip::SelfPadding{0.0, {}})};
  }();
  const auto touches_itself = [&](const Joints& q) {
    for (const auto& p : self_pairs(q)) if (start_self.count(p) == 0) return true;
    return false;
  };
  const auto truth = [&](const Joints& q) -> std::string { return truly_near(*s, q, 0.0) ? "물체" : touches_itself(q) ? "제 몸" : ""; };
  const auto print = [&](const char* kind, int number, const Joints& q) {
    std::printf("%s\t%u\t%d\t%.4f\t%.4f\t%.4f\t%.4f", kind, seed, number, q[0], q[1], q[2], q[3]);
    for (const auto& b : bodies) {
      const auto place = [&](const Joints& j) { return b->place(base_of(*s), values(j)); };
      std::string pairs;
      for (const auto& [i, j] : b->self_contacts(place(q), true, b->self_contacts(place(start), true))) pairs += b->link_name(i) + "/" + b->link_name(j) + ";";
      std::printf("\t%s", pairs.empty() ? "-" : pairs.c_str());
    }
    std::printf("\n");
  };
  int made = 0;
  std::array<int, 2> made_of{};
  for (int tries = 0; made < goals && tries < 20000; ++tries) {
    Joints goal;
    for (std::size_t k = 0; k < 4; ++k) goal[k] = std::uniform_real_distribution<double>(k == 0 ? -1.57 : kLower[k], k == 0 ? 1.57 : kUpper[k])(rng);
    const auto tip = mesh_.link_pose("end_effector_link", s->robot->pose, names(goal)).t;
    if (tip.x < kDeskX + 0.03 || tip.z < s->desk_top + 0.02 || tip.z > s->tallest || truly_near(*s, goal, 0.02)) continue;
    if (touches_itself(goal)) {  // 진짜 닿는 자세: 검사가 놓치면 안 되는 것
      print("touch", 0, goal);
      continue;
    }
    const bool detour = !manip::first_invalid(start, goal, truth).empty();
    if (made_of[detour] >= (goals + 1) / 2) continue;
    if (!plan("srf_moveit/RRTConnectPlanner", start, goal, truth).success) continue;
    ++made_of[detour], ++made, print("goal", made, goal);
  }
  std::fflush(stdout);
}

void Trial::print_way(const Setup& s, unsigned seed, int goal_number, const std::string& method, const manip::Trajectory& way) const {
  constexpr double kStep = 0.05;
  const auto at = [&](double time) {
    std::size_t i = 1;
    while (i + 1 < way.points.size() && way.points[i].time < time) ++i;
    if (way.points.size() < 2) return way.points.front().position;
    const auto &a = way.points[i - 1], &b = way.points[i];
    const double t = std::clamp((time - a.time) / std::max(b.time - a.time, 1e-9), 0.0, 1.0);
    Joints q;
    for (std::size_t k = 0; k < 4; ++k) q[k] = a.position[k] + (b.position[k] - a.position[k]) * t;
    return q;
  };
  double sum = 0.0, most = 0.0;
  int n = 0;
  for (double t = -1.5 * kStep; t < way.duration + 1.5 * kStep; t += kStep, ++n) {  // 0.05 초 간격의 3 차 차분. RRT 는 가속이 뚝 바뀌어 (저크 무한) 이 간격만큼으로 보인다
    const Joints q[4] = {at(t - 1.5 * kStep), at(t - 0.5 * kStep), at(t + 0.5 * kStep), at(t + 1.5 * kStep)};
    double here = 0.0;
    for (std::size_t k = 0; k < 4; ++k) here = std::max(here, std::abs(q[3][k] - 3 * q[2][k] + 3 * q[1][k] - q[0][k]) / (kStep * kStep * kStep));
    sum += here * here, most = std::max(most, here);
  }
  double gap = 0.06;
  for (const auto& point : way.points)
    body_->each(body_->place(base_of(s), values(point.position)), true, [&](const std::array<double, 3>& p, std::size_t) { return gap = std::min(gap, s.distance(p)), true; },
                [&](const std::array<double, 3>& p) { return s.distance(p) > manip::RobotBody::kGroupRadius + gap; });
  std::printf("way\t%u\t%d\t%s\t%.2f\t%.2f\t%.2f\t%.1f\t%s\n", seed, goal_number, method.c_str(), way.duration, std::sqrt(sum / std::max(n, 1)), most, 1000 * gap, way.note.c_str());
}

void Trial::picture(const Setup& s, const std::string& file, const std::vector<std::array<double, 3>>& trail) const {
  std::vector<render::Instance> all;
  render::add_basic_world_instances(s.world, all);
  mesh_.add_instances(s.robot->pose, s.robot->joint_positions(), all);
  auto points = std::make_shared<render::PointSet>();
  points->size = 0.006F;
  for (const auto& p : trail) points->positions.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])}), points->colors.push_back({230, 40, 40});
  if (!trail.empty()) {
    render::Instance dots;
    dots.points = points;
    all.push_back(dots);
  }
  render::Camera camera;
  camera.width = 1280, camera.height = 800;
  camera.set_fov(0.85);
  camera.cx = 640, camera.cy = 400;
  camera.world_from_optical = render::Pose::scale_free_look({0.75, -0.65, 0.72}, {0.10, 0.0, 0.14});
  render::Frame frame;
  std::printf("#그림 %s (%s)\n", file.c_str(), render::render_camera(camera, all, {}, frame).c_str());
  QImage(frame.rgb.data(), frame.width, frame.height, 3 * frame.width, QImage::Format_RGB888).save(QString::fromStdString(file));
}

void Trial::run(unsigned seed, int goals, const std::string& shots) {
  std::mt19937 rng(seed);
  noise_.seed(seed * 7U + 1U), held_ = {}, stamp_ = 0.0;
  auto s = make(rng, seed);
  recon::TsdfOptions options;
  options.voxel_size = kVoxel, options.clear_range = 8.0, options.device = device_;
  // 켠 직후: 다가온 적 없이 이 자리에서 2 s 본 것
  manip::PlanningScene::Map start_box;
  manip::SweptCells start_swept(kVoxel);
  {
    recon::TsdfMap first(options);
    first.carve_free_space(true);
    for (int i = 0; i < 10; ++i) shoot(*s, first, start_swept, s->robot->pose, joints_of(*s));
    if (first.lost()) return void(std::printf("#seed %u: 지도를 잃었다\n", seed));
    start_box = box(*s, first, false);
  }
  auto kept = std::make_unique<recon::TsdfMap>(options);
  auto& map = *kept;
  map.carve_free_space(true);
  shots_.clear();
  manip::SweptCells swept(kVoxel);
  {  // 다가오기
    const Joints q = joints_of(*s);
    for (int i = 24; i >= 0; --i) shoot(*s, map, swept, {s->robot->pose.x - approach * i / 24, s->robot->pose.y, s->robot->pose.theta}, q);
    // 5 cm 사이도 지나왔다
    for (int i = 120; i >= 0; --i) sweep(swept, srf_engine::math::compose(base_of(*s), {{-approach * i / 120, 0, 0}, {}}), q);
  }
  const auto drive_box = box(*s, map, false);
  const auto drive_swept = swept;
  // 둘러보기
  double clock = 0.0;                             // 둘러보기를 시작한 뒤 (시뮬 s)
  std::vector<std::pair<double, Joints>> passing;  // 언제 어디를 지났나
  int seen = 0, skipped = 0;
  std::string refused;
  std::map<std::string, int> skips;
  Motion looking;
  const auto go = [&](const Joints& q) {
    const auto now = scene(*s, box(*s, map, false), swept, manip::PlanningScene::Unseen::kIgnored);
    const auto planned = plan("srf_moveit/RRTConnectPlanner", joints_of(*s), q, [&](const Joints& j) { return now.why_invalid(j); });
    if (!planned.success) return refused = planned.error, false;
    const auto m = execute(*s, planned.trajectory, [&, tick = 0](double) mutable {
      clock += kDt;
      if (++tick % 6 == 0) sweep(swept, base_of(*s), joints_of(*s)), passing.emplace_back(clock, joints_of(*s));
      if (tick % 40 == 0) shoot(*s, map, swept, s->robot->pose, joints_of(*s));  // 움직이는 동안도 0.2 s 마다 쌓는다 (esdf 노드처럼)
    });
    looking.touched.insert(m.touched.begin(), m.touched.end()), looking.self = looking.self || m.self, looking.deepest = std::max(looking.deepest, m.deepest);
    return true;
  };
  auto t0 = Clock::now();
  bool right = false;
  {  // 켠 직후 둘러보기의 첫 움직임이 되나 — 둘러보기처럼 못 본 곳을 지나서 / 여느 목표처럼 막아서
    const Joints q{-1.5 * M_PI / 3.0, kCruise[1], kCruise[2], 59.0 * M_PI / 180.0 - 0.523598776 - kCruise[1] - kCruise[2]};
    for (const auto unseen : {manip::PlanningScene::Unseen::kIgnored, manip::PlanningScene::Unseen::kSweptFree}) {
      const auto view = scene(*s, start_box, start_swept, unseen);
      const auto planned = plan("srf_moveit/RRTConnectPlanner", joints_of(*s), q, [&](const Joints& j) { return view.why_invalid(j); });
      std::printf("first\t%u\t%s\t%d\t%s\n", seed, unseen == manip::PlanningScene::Unseen::kIgnored ? "look_around" : "goal", planned.success, planned.error.c_str());
    }
  }
  for (const double down : {59.0, 30.0, 0.0, -30.0, -60.0}) {
    right = !right;
    for (int k = -6; k <= 6; ++k) {
      const Joints q{(right ? k : -k) * 15.0 * M_PI / 180.0, kCruise[1], kCruise[2], down * M_PI / 180.0 - 0.523598776 - kCruise[1] - kCruise[2]};
      if (!go(q)) { ++skipped, ++skips[refused]; continue; }
      ++seen, clock += 0.5;  // 노드는 자세마다 0.5 s 쉰다 (settle_time)
      for (int i = 0; i < 2; ++i) shoot(*s, map, swept, s->robot->pose, joints_of(*s));
    }
  }
  const bool home = go(home_);
  const auto lost = [&](const recon::TsdfMap& m) {  // GPU 가 죽어 지도를 못 옮겼다 (옮겼으면 cpu 로 이어진다) — 이 장면은 셈에 넣지 않고 다시 돌린다
    if (!m.lost()) return false;
    std::printf("#seed %u: 지도를 잃었다\n", seed), std::fflush(stdout);
    return true;
  };
  if (lost(map)) return;
  std::string hit;
  for (const auto& c : looking.touched) hit += c + ";";
  std::printf("look\t%u\t%zu\t%d\t%d\t%d\t%d\t%zu\t%.1f\t%s\t%.0f\n", seed, s->shapes.size(), seen, skipped, home, looking.self, looking.touched.size(), 1000 * looking.deepest, hit.c_str(), ms_since(t0));
  for (const auto& [reason, n] : skips) std::printf("skip\t%u\t%d\t%s\n", seed, n, reason.c_str());
  if (!home) std::printf("home\t%u\t%s\n", seed, refused.c_str());  // 못 돌아온 장면도 뺄 수 없다: 아래에서 처음 자세로 옮겨 놓고 견준다. 진짜 설정은 이 장면을 따로 센다

  // 이 자리의 물리 상태로 되돌려 가며 견준다
  auto* physics = s->world.physics();
  const auto* model = physics->model();
  std::vector<double> qpos(physics->data()->qpos, physics->data()->qpos + model->nq);
  std::optional<msgs::Pose2D> placed;  // 나중에 놓은 캔
  const auto restore = [&] {
    std::copy(qpos.begin(), qpos.end(), physics->data()->qpos);
    std::fill(physics->data()->qvel, physics->data()->qvel + model->nv, 0.0);
    if (placed) s->spare.object->move_to(*placed, s->desk_top);
    mj_forward(model, physics->data());
    for (auto& o : s->world.objects()) if (!o->body.empty() || o.get() == s->robot) o->sync(*physics);
    for (auto& shape : s->shapes) shape.place();
    s->robot->set_arm_torque(false), s->step(), s->robot->set_arm_torque(true);
    command(*s, home_);
    for (int i = 0; i < 100; ++i) s->step();
  };
  if (!home) {  // 참 물체를 알고 돌아간다
    const auto back = plan("srf_moveit/RRTConnectPlanner", joints_of(*s), home_, [&](const Joints& q) { return truly_near(*s, q, 0.0) ? std::string("물체") : std::string(); });
    if (!back.success) return void(std::printf("#seed %u: 참을 알아도 처음 자세로 못 돌아간다\n", seed));
    if (!execute(*s, back.trajectory).touched.empty()) return void(std::printf("#seed %u: 처음 자세로 돌아가다 닿았다\n", seed));
    qpos.assign(physics->data()->qpos, physics->data()->qpos + model->nq);
  }
  restore();
  const Joints start = joints_of(*s);
  const auto start_self = self_pairs(start);
  const auto random = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
  const auto truth = [&](const Joints& q) -> std::string {
    if (truly_near(*s, q, 0.0)) return "물체";
    for (const auto& p : self_pairs(q)) if (start_self.count(p) == 0) return "제 몸";
    return "";
  };
  if (grasp) {
    using Cell = manip::PlanningScene::Cell;
    constexpr double kOpen = 0.0175;  // 앱의 grip_open
    // 막는 까닭을 가르기: 가짜 칸 (참 물체에서 2 cm 넘게) 을 지운 지도 · 번진 칸 (겉에 안 걸친 것) 까지 지운 지도로 다시 묻는다
    std::vector<std::pair<const char*, manip::PlanningScene::Map>> maps{{"real", box(*s, map, false)}, {"smallest_piece", box(*s, map, true)}, {"no_false", box(*s, map, false)}, {"no_bleed", box(*s, map, false)}};
    for (std::size_t i = 0; i < maps[0].second.cells.size(); ++i) {
      if (maps[0].second.cells[i] != Cell::kOccupied) continue;
      const double d = s->distance(middle(maps[0].second, i));
      if (d > 0.02) maps[2].second.cells[i] = Cell::kFree;
      if (d > 0.87 * kVoxel) maps[3].second.cells[i] = Cell::kFree;
    }
    const auto from_world = mesh_.link_pose("base_link", s->robot->pose, names(start)).inverse();
    const auto straight = [&](const Joints& from, const Joints& to) { return plan("srf_moveit/JointSpacePlanner", from, to, {}).trajectory; };
    int number = 0;
    for (const auto& target : s->shapes) {
      ++number;
      const auto& at = *target.object;
      const double far = std::hypot(at.pose.x - kShoulderX, at.pose.y), top = 2 * target.half[2];
      // 참 틈 (m): 팔 · 카메라 ↔ 이 물건, 손가락 ↔ 이 물건, 온몸 ↔ 다른 물건 · 책상 · 바닥
      const auto gaps = [&](const std::vector<Joints>& way) {
        std::array<double, 3> d{1.0, 1.0, 1.0};
        for (std::size_t n = 0; n < way.size(); ++n)
          for (int part = n == 0 ? 3 : 1; part <= 3; ++part) {  // 점 사이도 셋으로 나눠
            Joints q = way[n];
            if (n > 0) for (std::size_t k = 0; k < 4; ++k) q[k] = way[n - 1][k] + (way[n][k] - way[n - 1][k]) * part / 3.0;
            body_->each(body_->place(base_of(*s), values(q, kOpen)), true, [&](const std::array<double, 3>& p, std::size_t link) {
              auto& mine = d[body_->is_hand(link) ? 1 : 0];
              mine = std::min(mine, target.distance(p));
              const double dx = std::max({kDeskX - p[0], p[0] - kDeskX - kDeskDepth, 0.0}), dy = std::max(std::abs(p[1]) - kDeskWidth / 2, 0.0), dz = p[2] - s->desk_top;
              d[2] = std::min({d[2], p[2], dz > 0 ? std::hypot(dx, dy, dz) : dx > 0 || dy > 0 ? std::hypot(dx, dy) : dz});
              for (const auto& o : s->shapes) if (o.object != target.object) d[2] = std::min(d[2], o.distance(p));
              return true;
            });
          }
        return d;
      };
      const auto points = [](const manip::Trajectory& t) {
        std::vector<Joints> out;
        for (const auto& p : t.points) out.push_back(p.position);
        return out;
      };
      const auto view = [&](const manip::PlanningScene::Map& cells, int margin) {  // margin (cm): 참 크기에서 옆 · 위로 더한 것
        const double wide = 0.02 * margin, bottom = at.z + 0.01, high = at.z + top + 0.01 * margin;  // 바닥 쪽 1 cm 는 책상의 칸과 섞인다
        const auto& r = at.orientation;
        const manip::PlanningScene::Box allowed{{{at.pose.x, at.pose.y, (bottom + high) / 2}, {r[1], r[2], r[3], r[0]}}, {2 * target.half[0] + wide, 2 * (target.round ? target.half[0] : target.half[1]) + wide, high - bottom}};
        return manip::PlanningScene(body_, cells, swept, base_of(*s), values(start, kOpen), manip::PlanningScene::Unseen::kSweptFree, 0.01, {allowed});
      };
      if ((target.round ? target.half[0] : std::hypot(target.half[0], target.half[1])) <= 0.045) {  // 물건 가운데로, 숙인 각마다: 참으로는 2 cm 넘게 비는 자세만
        const auto tip = from_world.apply({at.pose.x, at.pose.y, at.z + target.half[2]});
        for (double down = 0.0; down <= 80.0; down += 10.0) {
          Joints q;
          std::string error;
          if (!chain_.ik({tip.x, tip.y, tip.z}, down * M_PI / 180.0, start, q, error)) continue;
          const auto d = gaps({q});
          if (d[0] <= 0.02 || d[2] <= 0.02 || !self_pairs(q).empty()) continue;
          for (const auto& [name, cells] : maps)
            for (const int margin : {0, 2, 3}) {
              const auto scene_now = view(cells, margin);
              const auto way = plan("srf_moveit/RRTConnectPlanner", start, q, [&](const Joints& j) { return scene_now.why_invalid(j); });
              const auto near = gaps(points(way.trajectory));
              std::printf("grasp\t%u\t%d\t%s\t%.3f\t%.0f\t%d\t%d\t%.1f\t%.1f\t%.1f\t%.1f\t%s\n", seed, number, name, far, down, margin, way.success, 1000 * d[0], 1000 * d[2], 1000 * near[0], 1000 * near[2], way.error.c_str());
            }
        }
      }
      // 앱의 집기 (recycling-ws pick.cpp · grasp.hpp): 위 8 cm → 곧게 내려간다. 선 것은 윗면 4 cm 아래를 88 도로, 낮은 것은 높이의 30 % 를 60 도로. 자리는 둘 다 참을 안다
      const double turn = at.pose.theta - std::atan2(at.pose.y, at.pose.x - kShoulderX);
      if ((target.round ? target.half[0] : std::abs(target.half[0] * std::sin(turn)) + std::abs(target.half[1] * std::cos(turn))) > 0.034) continue;  // 손가락 사이에 안 든다
      const bool standing = top > 0.08;
      const double z = at.z + (standing ? std::min(0.12, std::max(top / 2, top - 0.04)) : std::clamp(top * 0.3, 0.008, 0.03));
      const auto wrists = [&](double height) {
        std::vector<std::pair<double, Joints>> out;
        const auto p = from_world.apply({at.pose.x, at.pose.y, height});
        for (double pitch = -60.0; pitch <= 90.0; pitch += 5.0) {
          Joints q;
          std::string error;
          if (chain_.ik({p.x, p.y, p.z}, pitch * M_PI / 180.0, start, q, error)) out.emplace_back(pitch, q);
        }
        std::stable_sort(out.begin(), out.end(), [&](const auto& a, const auto& b) { const double w = standing ? 88.0 : 60.0; return std::abs(a.first - w) < std::abs(b.first - w); });
        if (out.size() > 4) out.resize(4);
        return out;
      };
      const auto above = wrists(z + 0.08), low = wrists(z);
      const auto line = [&](const char* method, const char* name, int margin, bool ok, double a, double b, const std::vector<Joints>& over, const std::vector<Joints>& down, const std::string& why) {
        const auto d = gaps(over), e = gaps(down);
        std::printf("pick\t%u\t%d\t%.3f\t%.3f\t%s\t%s\t%d\t%d\t%.0f\t%.0f\t%.1f\t%.1f\t%.1f\t%.1f\t%.1f\t%s\n", seed, number, far, top, method, name, margin, ok, a, b, 1000 * d[0], 1000 * d[1], 1000 * d[2], 1000 * e[0], 1000 * e[2], why.c_str());
      };
      if (above.empty() || low.empty()) { line("app", "-", 0, false, 0, 0, {}, {}, "안 닿는다"); continue; }
      line("app", "-", 0, true, above[0].first, low[0].first, points(straight(start, above[0].second)), points(straight(above[0].second, low[0].second)), "");
      for (const auto& [name, cells] : maps)
        for (const int margin : {2, 3}) {
          const auto scene_now = view(cells, margin);
          const auto check = [&](const Joints& j) { return scene_now.why_invalid(j); };
          std::string why;
          bool done = false;
          for (const auto& [a, qa] : above)
            for (const auto& [b, qb] : low) {
              if (done) continue;
              auto bad = manip::first_invalid(qa, qb, check);
              manip::PlanningResult over;
              if (bad.empty()) over = plan("srf_moveit/RRTConnectPlanner", start, qa, check), bad = over.error;
              if (bad.empty()) done = true, line("plan", name, margin, true, a, b, points(over.trajectory), points(straight(qa, qb)), "");
              else if (why.empty()) why = bad;
            }
          if (!done) line("plan", name, margin, false, 0, 0, {}, {}, why);
        }
    }
    std::printf("looked\t%u\t%.0f\n", seed, clock);  // 둘러보기에 든 시간 (시뮬 s)
    return void(std::fflush(stdout));
  }
  Views views;
  if (!shadows_.empty() || explain_refused) {
    using Cell = manip::PlanningScene::Cell;
    views = {{"0", box(*s, map, false)}, {"smallest_piece", box(*s, map, true)}, {"no_false", box(*s, map, false)}};
    for (auto& c : views.back().second.cells)  // 참 물체에서 2 cm 넘게 떨어진 물체 칸이 하나도 없었다면
      if (c == Cell::kOccupied && s->distance(middle(views.back().second, static_cast<std::size_t>(&c - views.back().second.cells.data()))) > 0.02) c = Cell::kFree;
    kept.reset();
    for (const double shadow : shadows_) {
      recon::TsdfMap hidden(options);
      hidden.carve_free_space(true);
      double stamp = 0.0;
      for (const auto& shot : shots_) {
        std::vector<std::array<float, 3>> left;
        for (std::size_t i = 0; i < shot.points.size(); ++i) if (shot.right_of[i] > shadow) left.push_back(shot.points[i]);
        hidden.integrate(left, {}, shot.map_from_camera, stamp += 0.2);
      }
      if (lost(hidden)) return;
      char name[16];
      std::snprintf(name, sizeof(name), "%.2f", shadow);
      views.emplace_back(name, box(*s, hidden, false));
    }
    const auto passed = passed_cells(views.front().second, swept);
    for (const auto& [name, m] : views) {
      std::size_t objects = 0, wrong = 0, inside = 0, unseen_cells = 0;
      for (std::size_t i = 0; i < m.cells.size(); ++i) {
        unseen_cells += m.cells[i] == Cell::kUnseen;
        if (m.cells[i] != Cell::kOccupied) continue;
        const bool is_false = s->distance(middle(m, i)) > 0.02;
        ++objects, wrong += is_false, inside += is_false && passed[i] != 0;
      }
      std::printf("cells\t%u\t%s\t%zu\t%zu\t%zu\t%zu\n", seed, name.c_str(), objects, wrong, inside, unseen_cells);
    }
  }
  std::vector<manip::Trajectory> gone;  // real 이 낸 길
  auto worked = swept;  // 둘러보기 + 목표를 다녀온 길
  int made = 0;
  std::array<int, 2> made_of{};
  for (int tries = 0; made < goals && tries < 20000; ++tries) {
    Joints goal;
    for (std::size_t k = 0; k < 4; ++k) goal[k] = random(k == 0 ? -1.57 : kLower[k], k == 0 ? 1.57 : kUpper[k]);
    const auto tip = mesh_.link_pose("end_effector_link", s->robot->pose, names(goal)).t;
    if (tip.x < kDeskX + 0.03 || tip.z < s->desk_top + 0.02 || tip.z > s->tallest) continue;
    if (truly_near(*s, goal, 0.02) || !truth(goal).empty()) continue;
    const bool detour = !manip::first_invalid(start, goal, truth).empty();
    if (made_of[detour] >= (goals + 1) / 2) continue;
    if (!plan("srf_moveit/RRTConnectPlanner", start, goal, truth).success) continue;
    ++made_of[detour], ++made;
    if (!views.empty()) {
      explain(*s, seed, made, start, goal, swept, views);
      continue;
    }
    if (seed % 2 == 0 && !compare)
      for (const double age : {0.0, 10.0, 30.0, 120.0}) {
        manip::SweptCells recent(kVoxel);
        for (const auto& [when, q] : passing) if (when >= clock - age) sweep(recent, base_of(*s), q);
        const auto view = scene(*s, box(*s, map, false), recent, manip::PlanningScene::Unseen::kSweptFree);
        const auto planned = plan("srf_moveit/RRTConnectPlanner", start, goal, [&](const Joints& q) { return view.why_invalid(q); });
        std::printf("forget\t%u\t%d\t%.0f\t%d\t%.0f\t%s\n", seed, made, age, planned.success, clock, planned.error.c_str());
      }
    for (const std::string& method : compare ? std::vector<std::string>{"now", "sim", "opt", "opt_free", "sim_15", "real", "real_15"} : std::vector<std::string>{"now", "sim", "real_start", "real_drive", "real"}) {
      const auto t1 = Clock::now();
      manip::PlanningResult planned;
      Joints target = goal;
      if (method == "now") {
        planned = plan("srf_moveit/CartesianPlanner", start, goal, {});
      } else {
        const bool at_start = method == "real_start", drove = method == "real_drive";
        const auto view = scene(*s, at_start ? start_box : drove ? drive_box : box(*s, map, !method.starts_with("real")), at_start ? start_swept : drove ? drive_swept : swept, manip::PlanningScene::Unseen::kSweptFree);
        const auto check = [&](const Joints& q) { return view.why_invalid(q); };
        if (method.ends_with("_15") && !check(goal).empty()) {
          const auto near = manip::nearby_goal([&](double change, const Joints& seed, Joints& q) {
            std::string error;
            return std::abs(chain_.pitch_down(goal) + change) <= 1.5 && chain_.ik(chain_.tcp(goal), chain_.pitch_down(goal) + change, seed, q, error);
          }, start, 15.0 * M_PI / 180.0, check);
          if (near) target = near->joints;
        }
        planned = plan(method.starts_with("opt") ? method : "srf_moveit/RRTConnectPlanner", start, target, check, &view);
      }
      const double took = ms_since(t1);
      if (compare && planned.success) print_way(*s, seed, made, method, planned.trajectory);
      Motion m;
      bool arrived = false, mesh_hit = false;
      if (planned.success) {
        for (std::size_t i = 0; i + 1 < planned.trajectory.points.size() && !mesh_hit; ++i) mesh_hit = truly_near(*s, planned.trajectory.points[i].position, 0.0);  // 계획한 길이 진실로 (메시 그대로) 닿나
        std::vector<std::array<double, 3>> trail;
        const std::string stem = shots.empty() ? "" : shots + "/" + std::to_string(seed) + "-" + std::to_string(made) + "-" + method;
        if (!shots.empty()) picture(*s, stem + "-0.png", {});
        int shot = 0;
        m = execute(*s, planned.trajectory, [&, tick = 0](double time) mutable {
          if (method == "real" && ++tick % 6 == 0) sweep(worked, base_of(*s), joints_of(*s));
          if (shots.empty()) return;
          const auto p = s->robot->tcp_world();
          if (trail.empty() || std::hypot(p[0] - trail.back()[0], p[1] - trail.back()[1], p[2] - trail.back()[2]) > 0.004) trail.push_back(p);
          for (const double part : {0.25, 0.5, 0.75})
            if (shot == static_cast<int>(part * 4) - 1 && time >= part * planned.trajectory.duration) ++shot, picture(*s, stem + "-" + std::to_string(shot) + ".png", trail);
        });
        if (!shots.empty()) picture(*s, stem + "-4.png", trail);
        arrived = true;
        for (std::size_t k = 0; k < 4; ++k) arrived = arrived && std::abs(m.end[k] - target[k]) < 0.05;
        restore();
      }
      std::string by;
      for (const auto& c : m.touched) by += c + ";";
      for (const auto& c : m.self_by) by += "제 몸 " + c + ";";
      if (method == "real" && planned.success) gone.push_back(planned.trajectory);
      std::printf("goal\t%u\t%d\t%d\t%s\t%d\t%d\t%d\t%d\t%.1f\t%d\t%.3f\t%.1f\t%.1f\t%s\t%s\n", seed, made, detour, method.c_str(), planned.success, planned.success && arrived, !m.touched.empty(), m.self, 1000 * m.deepest, mesh_hit, m.lag, took, planned.trajectory.duration, by.c_str(), planned.error.c_str());
    }
    std::fflush(stdout);
  }
  if (made < goals) std::printf("#seed %u: 목표를 %d 개만 찾았다\n", seed, made);
  if (!views.empty() || !shots.empty() || compare) return;

  // 위험: 본 뒤에 바뀐 것. 캔을 몸이 지나온 자리에 놓고 (지도는 그대로) 그 캔을 피해 갈 수 있는 목표로 간다
  const auto cells = box(*s, map, false);
  const auto passed = passed_cells(cells, worked);
  std::mt19937 dice(seed * 13U + 5U);
  const auto roll = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(dice); };
  auto& spare = s->spare;
  const auto nearest = [&](const manip::Trajectory& way) {  // 이 길의 몸이 그 캔에 가장 가까울 때 (m, 6 cm 넘으면 6 cm)
    double gap = 0.06;
    for (const auto& point : way.points)
      body_->each(body_->place(base_of(*s), values(point.position)), true, [&](const std::array<double, 3>& q, std::size_t) { return gap = std::min(gap, spare.distance(q)), true; },
                  [&](const std::array<double, 3>& q) { return spare.distance(q) > manip::RobotBody::kGroupRadius + gap; });
    return gap;
  };
  {
    using Cell = manip::PlanningScene::Cell;
    const auto before = passed_cells(cells, swept);
    const auto body = body_->place(base_of(*s), values(start));
    const auto shoulder = mesh_.link_pose("link2", s->robot->pose, names(start)).t;
    manip::SweptCells standing(kVoxel);
    sweep(standing, base_of(*s), start);
    const auto mine = passed_cells(cells, standing);
    for (std::size_t g = 0; g < gone.size(); ++g) {
      std::set<std::size_t> used;
      for (const auto& point : gone[g].points)
        body_->each(body_->place(base_of(*s), values(point.position)), true, [&](const std::array<double, 3>& p, std::size_t) {
          std::array<int, 3> c{};
          for (std::size_t k = 0; k < 3; ++k) c[k] = static_cast<int>(std::floor(p[k] / cells.voxel_size)) - cells.low[k];
          if (c[0] < 0 || c[1] < 0 || c[2] < 0 || c[0] >= cells.size[0] || c[1] >= cells.size[1] || c[2] >= cells.size[2]) return true;
          const auto i = static_cast<std::size_t>(c[0]) + static_cast<std::size_t>(cells.size[0]) * (static_cast<std::size_t>(c[1]) + static_cast<std::size_t>(cells.size[1]) * static_cast<std::size_t>(c[2]));
          if (cells.cells[i] == Cell::kUnseen && mine[i] == 0) used.insert(i);
          return true;
        });
      std::printf("use\t%u\t%zu\t%zu\n", seed, g + 1, used.size());
    }
    std::array<std::vector<std::size_t>, 2> kinds;  // 몸만 · 카메라도
    std::array<int, 2> desk{};                      // 그 가운데 책상 위 15 cm 안
    for (std::size_t i = 0; i < cells.cells.size(); ++i) {
      if (before[i] == 0 || cells.cells[i] == Cell::kOccupied) continue;
      const std::size_t kind = cells.cells[i] == Cell::kUnseen ? 0 : 1;
      const auto p = middle(cells, i);
      if (std::hypot(p[0] - shoulder.x, p[1] - shoulder.y, p[2] - shoulder.z) > 0.40) continue;
      kinds[kind].push_back(i), desk[kind] += p[0] > kDeskX && p[2] > s->desk_top && p[2] < s->desk_top + 0.15;
    }
    for (std::size_t kind = 0; kind < 2; ++kind) {
      int put = 0, paths = 0, crossed = 0, close = 0;
      for (int tries = 0; put < 20 && tries < 400 && !kinds[kind].empty(); ++tries) {
        const auto p = middle(cells, kinds[kind][std::uniform_int_distribution<std::size_t>(0, kinds[kind].size() - 1)(dice)]);
        spare.object->pose = {p[0], p[1], 0.0}, spare.object->z = p[2] - spare.half[2], spare.object->orientation = {1, 0, 0, 0}, spare.place();
        if (!body_->each(body, true, [&](const std::array<double, 3>& q, std::size_t) { return spare.distance(q) > 0.03; })) continue;
        ++put;
        for (const auto& way : gone) {
          ++paths;
          const double gap = nearest(way);
          crossed += gap <= 0.0, close += gap <= 0.01;
        }
      }
      std::printf("air\t%u\t%s\t%zu\t%d\t%d\t%d\t%d\t%d\n", seed, kind == 0 ? "only_body" : "seen", kinds[kind].size(), desk[kind], put, paths, crossed, close);
    }
    restore();
  }
  if (approach < 1.2) return void(std::fflush(stdout));
  int spots = 0, elsewhere = 0, visible = 0, only_body = 0;
  for (int tries = 0; (spots < 3 || visible < 3) && tries < 600; ++tries) {
    const msgs::Pose2D at{roll(0.14, 0.36), roll(-0.30, 0.30), 0.0};
    spare.object->pose = at, spare.object->z = s->desk_top, spare.object->orientation = {1, 0, 0, 0}, spare.place();
    if (std::any_of(s->shapes.begin(), s->shapes.end(), [&](const Shape& o) { return std::hypot(o.object->pose.x - at.x, o.object->pose.y - at.y) < (o.round ? o.half[0] : std::hypot(o.half[0], o.half[1])) + spare.half[0] + 0.01; })) continue;
    if (!body_->each(body_->place(base_of(*s), values(start)), true, [&](const std::array<double, 3>& p, std::size_t) { return spare.distance(p) > 0.03; })) continue;
    int inside = 0, through = 0, only = 0;  // 캔의 칸 · 그 가운데 몸이 지나온 것 · 카메라는 못 봤고 몸만 지나온 것
    for (std::size_t i = 0; i < cells.cells.size(); ++i)
      if (spare.distance(middle(cells, i)) <= 0.0) ++inside, through += passed[i], only += passed[i] && cells.cells[i] == manip::PlanningScene::Cell::kUnseen;
    if (through == 0) { ++elsewhere; continue; }
    only_body += only > 0;
    if (visible >= 3) continue;
    placed = at, restore();
    if (std::hypot(spare.object->pose.x - at.x, spare.object->pose.y - at.y) > 0.005) { placed.reset(), restore(); continue; }
    spare.place();
    s->shapes.push_back(spare);
    Scene now;
    render::add_basic_world_instances(s->world, now.instances);
    const auto shot = look(mesh_, realsense_srf::sim::DepthModel::d435(), now, s->robot->pose, start, noise_, held_);
    const auto on_can = std::count_if(shot.points.begin(), shot.points.end(), [&](const std::array<float, 3>& p) {
      const auto q = srf_engine::math::apply(shot.map_from_camera, msgs::Vector3{p[0], p[1], p[2]});
      return spare.distance({q.x, q.y, q.z}) < 0.015;
    });
    const bool wanted = (on_can >= 20 ? visible : spots)++ < 3;
    for (int tried = 0, done = 0; wanted && done < 2 && tried < 5000; ++tried) {
      Joints goal;
      for (std::size_t k = 0; k < 4; ++k) goal[k] = roll(k == 0 ? -1.57 : kLower[k], k == 0 ? 1.57 : kUpper[k]);
      const auto tip = mesh_.link_pose("end_effector_link", s->robot->pose, names(goal)).t;
      if (tip.x < kDeskX + 0.03 || tip.z < s->desk_top + 0.02 || tip.z > s->tallest || truly_near(*s, goal, 0.02) || !truth(goal).empty()) continue;
      if (!plan("srf_moveit/RRTConnectPlanner", start, goal, truth).success) continue;
      ++done;
      for (const std::string method : {"now", "real"}) {
        manip::PlanningResult planned;
        if (method == "now") {
          planned = plan("srf_moveit/CartesianPlanner", start, goal, {});
        } else {
          const auto view = scene(*s, cells, worked, manip::PlanningScene::Unseen::kSweptFree);
          planned = plan("srf_moveit/RRTConnectPlanner", start, goal, [&](const Joints& q) { return view.why_invalid(q); });
        }
        std::set<std::size_t> unseen_way, seen_way;  // 계획한 길의 팔이 캔 속에서 지나는 칸: 몸만 지나온 것 · 카메라가 비었다고 본 것
        Motion m;
        double moved = 0.0, gap = 0.0;
        if (planned.success) {
          gap = nearest(planned.trajectory);
          for (const auto& point : planned.trajectory.points)
            body_->each(body_->place(base_of(*s), values(point.position)), true, [&](const std::array<double, 3>& p, std::size_t) {
              if (spare.distance(p) > 0.0) return true;
              std::array<int, 3> c{};
              for (std::size_t k = 0; k < 3; ++k) c[k] = static_cast<int>(std::floor(p[k] / cells.voxel_size)) - cells.low[k];
              const auto i = static_cast<std::size_t>(c[0]) + static_cast<std::size_t>(cells.size[0]) * (static_cast<std::size_t>(c[1]) + static_cast<std::size_t>(cells.size[1]) * static_cast<std::size_t>(c[2]));
              (cells.cells[i] == manip::PlanningScene::Cell::kFree ? seen_way : unseen_way).insert(i);
              return true;
            }, [&](const std::array<double, 3>& p) { return spare.distance(p) > manip::RobotBody::kGroupRadius; });
          m = execute(*s, planned.trajectory);
          moved = std::hypot(spare.object->pose.x - at.x, spare.object->pose.y - at.y, spare.object->z - s->desk_top);
        }
        int can = 0, others = 0;
        for (const auto& t : m.touched) (t.substr(t.find('>') + 1) == spare.object->body ? can : others) += 1;
        std::printf("risk\t%u\t%d\t%d\t%d\t%s\t%d\t%d\t%d\t%d\t%.1f\t%.0f\t%d\t%d\t%d\t%zu\t%zu\t%.0f\t%s\n", seed, spots + visible, static_cast<int>(on_can), done, method.c_str(), planned.success, can > 0, others > 0, m.self, 1000 * m.deepest, 1000 * moved, inside, through, only, unseen_way.size(), seen_way.size(), 1000 * gap, planned.error.c_str());
        if (planned.success) restore();
        s->shapes.back().place(), spare.place();
      }
    }
    s->shapes.pop_back();
    placed.reset(), restore();
  }
  std::printf("spots\t%u\t%d\t%d\t%d\t%d\n", seed, spots, visible, elsewhere, only_body);
  std::fflush(stdout);
}

// 노드 그대로 (서비스 · 액션 · TF · 실제 시간): 다가온다 → 둘러보기를 시작하고 멈춰 본다 → 다시 시작해 끝까지 → 목표마다 move_action
class WorldControl final : public srf_control::Control {
 public:
  WorldControl(std::function<std::map<std::string, double>()> read, std::function<void(const Joints&, double)> write, const Joints& start) : read_(std::move(read)), write_(std::move(write)) {
    for (const char* j : kNames) state_.push_back(std::make_shared<srf_control::StateInterface>(std::string(j) + "/position"));
    for (std::size_t k = 0; k < 5; ++k) command_.push_back(std::make_shared<srf_control::CommandInterface>(std::string(kNames[k]) + "/position", k < 4 ? start[k] : kGrip));
  }
  std::vector<std::shared_ptr<srf_control::StateInterface>> export_state_interfaces() override { return state_; }
  std::vector<std::shared_ptr<srf_control::CommandInterface>> export_command_interfaces() override { return command_; }
  bool read(double, double) override {
    const auto j = read_();
    for (std::size_t k = 0; k < state_.size(); ++k) state_[k]->set(j.at(kNames[k]));
    return true;
  }
  bool write(double, double) override { return write_({command_[0]->get(), command_[1]->get(), command_[2]->get(), command_[3]->get()}, command_[4]->get()), true; }

 private:
  static constexpr std::array<const char*, 6> kNames{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint", "gripper_right_joint"};
  std::function<std::map<std::string, double>()> read_;
  std::function<void(const Joints&, double)> write_;
  std::vector<std::shared_ptr<srf_control::StateInterface>> state_;
  std::vector<std::shared_ptr<srf_control::CommandInterface>> command_;
};

bool Trial::run_nodes(unsigned seed, int goals, const std::string& config) {
  using Params = std::map<std::string, srf_engine::ParamValue>;
  std::mt19937 rng(seed);
  noise_.seed(seed * 7U + 1U), held_ = {};
  auto s = make(rng, seed);
  const auto settings = srf_engine::yaml::load(config);
  const auto read_file = [](const std::string& path) { std::stringstream t; t << std::ifstream(path).rdbuf(); return t.str(); };
  srf_engine::Context::Options context_options;
  context_options.packages = packages_;
  srf_engine::Context context(context_options);
  srf_engine::Node world(context, "world");

  // 물리 (실제 시간) · 바퀴 자리 (다가오는 동안은 센서만 움직인다) · 카메라
  std::mutex mutex;  // s · motion · base_x
  Motion motion;
  double base_x = -1.2;
  std::atomic<bool> stop{false};
  const auto before = self_pairs(joints_of(*s));
  srf_control::ControlRegistry hardware;
  hardware.add("trial/World", [&] {
    return std::make_unique<WorldControl>([&] { std::lock_guard<std::mutex> lock(mutex); return s->robot->joint_positions(); },
        [&](const Joints& q, double) { std::lock_guard<std::mutex> lock(mutex); command(*s, q); }, joints_of(*s));
  });
  srf_control::ControllerManagerNode manager(context, "controller_manager", Params{{"update_rate", 50.0}, {"hardware.plugin", std::string("trial/World")},
      {"controller_plugins", std::vector<std::string>{"joint_state_broadcaster", "joint_trajectory_controller"}}, {"joint_state_broadcaster.type", std::string("joint_state_broadcaster/JointStateBroadcaster")},
      {"joint_trajectory_controller.type", std::string("joint_trajectory_controller/JointTrajectoryController")}, {"joint_trajectory_controller.joints", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}}}, hardware);
  srf_tf::RobotStatePublisherNode state_publisher(context, "robot_state_publisher", Params{{"robot_description", read_file(urdf_)}});
  world.publish("robot_description", msgs::String{read_file(urdf_)}, srf_engine::QOS_LATCHED);
  recon::EsdfNode esdf(context, "esdf", srf_engine::to_parameters(settings["esdf"]));
  auto planner_params = srf_engine::to_parameters(settings["moveit_planner"]);
  planner_params["robot_description_semantic"] = read_file(srdf_);
  manip::MoveItPlannerNode planner(context, "moveit_planner", planner_params);
  manip::MoveItExecutorNode executor(context, "moveit_executor", Params{{"controller_manager.plugin", std::string("srf_moveit/SimpleControllerManager")}, {"controller_manager.action", std::string("joint_trajectory_controller/follow_joint_trajectory")}});
  manip::MoveGroupNode group(context, "move_group", srf_engine::to_parameters(settings["move_group"]));

  std::thread physics([&] {
    srf_tf::TransformBroadcaster tf(world);
    auto next = Clock::now();
    for (int tick = 0; !stop.load(); ++tick) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        s->step(), read_contacts(*s, motion);
        base_x = std::min(0.0, base_x + 0.2 * kDt);
        if (tick % 10 == 0) for (const auto& p : self_pairs(joints_of(*s))) motion.self = motion.self || before.count(p) == 0;
      }
      if (tick % 4 == 0) {
        msgs::TransformStamped odom;
        odom.header = {world.now(), "odom"}, odom.child_frame_id = body_->root();
        odom.transform = {{s->robot->pose.x + base_x, s->robot->pose.y, 0.0}, srf_engine::math::from_yaw(s->robot->pose.theta)};
        tf.send_transform(odom);
      }
      std::this_thread::sleep_until(next += std::chrono::microseconds(static_cast<int>(kDt * 1e6)));
    }
  });
  std::thread camera([&] {
    const auto model = realsense_srf::sim::DepthModel::d435();
    while (!stop.load()) {
      const auto began = Clock::now();
      Scene view;
      Joints q;
      msgs::Pose2D base;
      double stamp = 0.0;
      {
        std::lock_guard<std::mutex> lock(mutex);
        render::add_basic_world_instances(s->world, view.instances);
        q = joints_of(*s), base = s->robot->pose, base.x += base_x, stamp = world.now();
      }
      const auto shot = look(mesh_, model, view, base, q, noise_, held_);
      world.publish("points", recon::make_cloud(shot.points, std::vector<std::array<std::uint8_t, 3>>(shot.points.size()), "camera_depth_optical_frame", stamp), srf_engine::QOS_SENSOR_DATA);
      std::this_thread::sleep_until(began + std::chrono::milliseconds(200));
    }
  });
  std::mutex status_mutex;
  std::string status;
  world.subscribe<msgs::String>("moveit_status", [&](const msgs::String& m) { std::lock_guard<std::mutex> lock(status_mutex); status = m.data; }, srf_engine::QOS_DEFAULT);
  const auto now_joints = [&] { std::lock_guard<std::mutex> lock(mutex); return joints_of(*s); };
  const auto look_around = [&](bool on) {
    const auto r = world.call_service<msgs::SetBoolRequest, msgs::SetBoolResponse>("move_group/look_around", msgs::SetBoolRequest{on});
    std::printf("[노드] look_around %s → %d %s\n", on ? "true" : "false", r.success, r.message.c_str());
    return r.success;
  };
  const auto wait_look = [&](double seconds) {  // 둘러보기가 끝난 말을 기다린다
    for (const auto end = Clock::now() + std::chrono::duration<double>(seconds); Clock::now() < end; std::this_thread::sleep_for(std::chrono::milliseconds(20))) {
      std::lock_guard<std::mutex> lock(status_mutex);
      for (const char* word : {"둘러보기 끝", "둘러보기 멈춤", "둘러보기 실패"}) if (status.rfind(word, 0) == 0) return status;
    }
    return std::string("시간 초과");
  };
  const auto spread = [](const Joints& a, const Joints& b) { double d = 0; for (std::size_t k = 0; k < 4; ++k) d = std::max(d, std::abs(a[k] - b[k])); return d; };
  bool good = true;
  std::this_thread::sleep_for(std::chrono::milliseconds(7000));  // 다가온다
  const Joints start = now_joints();
  good = spread(start, home_) < 0.05 && good;  // 부르기 전에는 스스로 움직이지 않는다
  std::printf("[노드] 7 s 동안 스스로 움직인 관절 %.3f rad\n", spread(start, home_));
  // 시작하고 1.5 s 뒤에 멈춘다
  good = look_around(true) && good;
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  const auto asked = Clock::now();
  look_around(false);
  const auto stopped = wait_look(5.0);
  const double took = ms_since(asked);
  const Joints there = now_joints();
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  std::printf("[노드] 멈추라 → %.0f ms 뒤 '%s', 간 각 %.2f rad, 그 뒤 1.5 s 에 %.3f rad\n", took, stopped.c_str(), spread(start, there), spread(there, now_joints()));
  good = stopped.rfind("둘러보기 멈춤", 0) == 0 && spread(there, now_joints()) < 0.05 && good;
  { std::lock_guard<std::mutex> lock(status_mutex); status.clear(); }
  good = look_around(true) && good;
  const auto t0 = Clock::now();
  const auto looked = wait_look(500.0);
  std::printf("[노드] %s (%.0f s)\n", looked.c_str(), ms_since(t0) / 1000);
  good = looked.rfind("둘러보기 끝", 0) == 0 && good;
  // 목표
  srf_engine::ActionClient<manip::MoveGroupGoal, manip::MoveGroupFeedback, manip::MoveGroupResult> client(world, manip::MOVE_ACTION);
  int arrived = 0, refused = 0, made = 0;
  for (int tries = 0; made < goals && tries < 20000; ++tries) {
    Joints goal;
    for (std::size_t k = 0; k < 4; ++k) goal[k] = std::uniform_real_distribution<double>(k == 0 ? -1.57 : kLower[k], k == 0 ? 1.57 : kUpper[k])(rng);
    {
      std::lock_guard<std::mutex> lock(mutex);
      const auto tip = mesh_.link_pose("end_effector_link", s->robot->pose, names(goal)).t;
      if (tip.x < kDeskX + 0.03 || tip.z < s->desk_top + 0.02 || tip.z > s->tallest || truly_near(*s, goal, 0.02)) continue;
      bool self = false;
      for (const auto& p : self_pairs(goal)) self = self || before.count(p) == 0;
      if (self) continue;
    }
    ++made;
    manip::MoveGroupGoal request;
    request.joint_goal.assign(goal.begin(), goal.end()), request.cartesian = false;
    const auto result = std::any_cast<manip::MoveGroupResult>(client.send_goal(request)->result(120.0).result);
    const double off = spread(now_joints(), goal);
    if (result.error_code == manip::MoveGroupResult::NONE) arrived += off < 0.05;
    else ++refused;
    std::printf("[노드] 목표 %d: %s (남은 각 %.3f rad)\n", made, result.error_code == manip::MoveGroupResult::NONE ? "갔다" : result.error_msg.c_str(), off);
  }
  stop.store(true), physics.join(), camera.join();
  std::string by;
  for (const auto& c : motion.touched) by += c + ";";
  std::printf("[노드] seed %u: 목표 %d · 도착 %d · 거절 %d · 닿음 %s · 제 몸 %d\n", seed, made, arrived, refused, by.empty() ? "없음" : by.c_str(), motion.self);
  return good && motion.touched.empty() && !motion.self && arrived + refused == made;
}

}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--self", "--compare", "--explain", "--pieces", "--grasp", "--floor"});
  const std::string urdf = args.get("--urdf", std::string()), srdf = args.get("--srdf", std::string()), shots = args.get("--shots", std::string());
  std::map<std::string, std::string> packages;
  std::stringstream list(args.get("--packages", std::string()));
  for (std::string item; std::getline(list, item, ',');)
    if (const auto eq = item.find('='); eq != std::string::npos) packages[item.substr(0, eq)] = item.substr(eq + 1);
  if (urdf.empty() || srdf.empty() || packages.empty()) return std::fprintf(stderr, "usage: arm_planning_trial --urdf FILE.urdf --srdf FILE.srdf --packages 이름=폴더,… [--from 1000] [--scenes 10] [--goals 4] [--device cpu] [--approach 1.2] [--shots DIR] [--why 0.1,0.2] [--explain] [--self] [--pieces] [--grasp] [--floor] [--compare]\n"), 2;
  if (!shots.empty()) std::filesystem::create_directories(shots);
  std::vector<double> shadows;
  std::stringstream why(args.get("--why", std::string()));
  for (std::string item; std::getline(why, item, ',');) shadows.push_back(std::stod(item));
  Trial trial(urdf, srdf, packages, args.get("--device", std::string("cpu")), shadows);
  trial.approach = args.get("--approach", 1.2), trial.compare = args.flag("--compare"), trial.explain_refused = args.flag("--explain"), trial.grasp = args.flag("--grasp"), trial.on_floor = args.flag("--floor");
  if (const auto config = args.get("--nodes", std::string()); !config.empty()) return trial.run_nodes(static_cast<unsigned>(args.get("--from", 1)), args.get("--goals", 4), config) ? 0 : 1;
  const int from = args.get("--from", 1000), scenes = args.get("--scenes", 10), goals = args.get("--goals", 4);
  for (int seed = from; seed < from + scenes; ++seed) args.flag("--pieces") ? trial.run_pieces(static_cast<unsigned>(seed), goals) : args.flag("--self") ? trial.run_self(static_cast<unsigned>(seed), goals) : trial.run(static_cast<unsigned>(seed), goals, shots);
}
