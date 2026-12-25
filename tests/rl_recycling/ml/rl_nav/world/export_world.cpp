// 배울 세상을 지금 시뮬레이터와 계획기에서 그대로 꺼낸다 (창 · 카메라 없이).
//   export_world <낼 폴더>  →  world.xml (시설 + 로봇 + 상자 3, 물품 없음) · qpos0.txt (주행 자세) · footprint.txt (계획기가 쓴 몸: 첫 줄 빈 손, 둘째 줄 물건을 든 때) · scenes_{train,eval,test,final,compare,rules,more}.txt
//     · map.txt (지도: 가로 세로 칸 크기 원점 x y, 그리고 칸마다 비용, 아래 줄부터) · plans.txt (planner.py 의 답안: 진짜 costmap · navfn 이 낸 것)
//   plans: 한 줄에 하나 = 물건을 들었나 · 시작 x y · 목표 x y · 팽창한 비용 (칸마다) · 점 수 (0 = 길 없음) · 길 (x y) ...
//   scenes: 한 줄에 하나 = 씨 · 물건을 들었나 (0 | 1) · 시작 x y yaw · 목표 x y yaw · 상자 수 · 상자 (x y yaw) × 3 · 점 수 · 길 (x y) ...
#include <QGuiApplication>
#include <array>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <random>
#include <stdexcept>
#include <string>

#include "robot/waffle_pi_arm.hpp"
#include "robot_body.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_nav/planners/navfn_planner.hpp"
#include "world/recycling_world.hpp"

using namespace rl_recycling::sim;
using Obstacle = RecyclingWorld::Obstacle;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kBoxes = 3;
constexpr double kHeldFront = 0.167, kHeldSide = 0.045;  // 주행 자세로 든 물건이 나오는 앞 끝 · 반폭 (집어 들어 잰 가장 큰 값: 누운 페트)
constexpr std::array<double, 4> kCruise{-0.0001, -0.7636, -0.0893, 1.3569};  // configs/poses/manipulator.json 의 cruise (주행 자세)

struct Planner {  // 앱의 global_costmap (지도만, footprint · 팽창 0.25 / 3.0) + GridBased
  Planner(const srf_engine::msgs::OccupancyGrid& map, const std::array<std::string, 2>& footprints) : node(context, "planner_server"), map_costs(srf_nav::Costmap::from_occupancy_grid(map)) {
    for (std::size_t k = 0; k < 2; ++k) bodies[k] = *srf_nav::make_footprint_from_string(footprints[k]);
    navfn.configure(node, "GridBased");
  }
  [[nodiscard]] srf_nav::Costmap costmap(const std::vector<Obstacle>& boxes, bool holding) const {
    srf_nav::Costmap costs = map_costs;
    costs.footprint = bodies[holding];
    for (int j = 0; j < costs.height; ++j)
      for (int i = 0; i < costs.width; ++i) {
        const auto [x, y] = costs.map_to_world(i, j);
        for (const auto& box : boxes) if (box.distance(x, y) < costs.resolution / 2) costs.set_cost(i, j, srf_nav::LETHAL_OBSTACLE);
      }
    costs.inflate(srf_nav::calculate_min_and_max_distances(costs.footprint).first, 0.25, 3.0);
    return costs;
  }
  srf_engine::Context context;
  srf_engine::Node node;
  srf_nav::Costmap map_costs;
  std::array<decltype(srf_nav::Costmap::footprint), 2> bodies;  // 빈 손 · 물건을 든 때
  srf_nav::NavfnPlanner navfn;
};

void write_scenes(const std::string& path, Planner& planner, const srf_simulator::worlds::RecyclingFacilityLayout& layout, unsigned first, unsigned last, int per_seed) {
  std::FILE* out = std::fopen(path.c_str(), "w");
  if (out == nullptr) throw std::runtime_error("쓸 수 없다: " + path);
  const std::array<srf_nav::Costmap, 2> empties{planner.costmap({}, false), planner.costmap({}, true)};
  const auto& area = layout.work_area;
  int written = 0, no_way = 0;
  for (unsigned seed = first; seed <= last; ++seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const auto place = [&](const srf_nav::Costmap& costs) {  // 몸이 벽 · 상자에 안 닿는 아무 자세
      for (;;) {
        const srf_nav::Pose2 p{0.1 + unit(rng) * (layout.hall_x - 0.2), 0.1 + unit(rng) * (layout.hall_y - 0.2), (unit(rng) * 2 - 1) * kPi};
        if (costs.cost_at(p.x, p.y) < srf_nav::INSCRIBED_INFLATED_OBSTACLE && costs.footprint_cost(p.x, p.y, p.yaw) < srf_nav::INSCRIBED_INFLATED_OBSTACLE) return p;
      }
    };
    for (int made = 0; made < per_seed;) {
      const bool holding = (seed + static_cast<unsigned>(made)) % 2 == 1;  // 반은 물건을 들고 간다
      const auto& empty = empties[holding];
      const srf_nav::Pose2 start = place(empty), goal = place(empty);
      if (std::hypot(goal.x - start.x, goal.y - start.y) < 0.4) continue;
      std::vector<Obstacle> boxes;  // RecyclingFacilityWorld::place_obstacles 의 규칙 + 목표 자리를 덮지 않게
      const int count = 1 + static_cast<int>(rng() % kBoxes);
      for (int attempt = 0; attempt < 300 && static_cast<int>(boxes.size()) < count; ++attempt) {
        const Obstacle box{area.min_x + unit(rng) * (area.max_x - area.min_x), area.min_y + unit(rng) * (area.max_y - area.min_y), (unit(rng) * 2 - 1) * kPi};
        bool ok = layout.wall_clearance(box.x, box.y) > 0.30 && !layout.robot_cell.contains(box.x, box.y, -0.25) && std::hypot(box.x - start.x, box.y - start.y) > 0.45 &&
                  std::hypot(box.x - goal.x, box.y - goal.y) > 0.45;
        for (const auto& bin : layout.bins) ok = ok && std::hypot(box.x - bin.x, box.y - bin.y) > 0.55;
        for (const auto& other : boxes) ok = ok && std::hypot(box.x - other.x, box.y - other.y) > 0.45;
        if (ok) boxes.push_back(box);
      }
      std::vector<std::pair<double, double>> way;
      try {
        way = planner.navfn.create_plan(empty, start, goal);                      // 길은 앱처럼 지도만 보고 (상자를 모른다)
        (void)planner.navfn.create_plan(planner.costmap(boxes, holding), start, goal);     // 상자를 돌아가는 길이 있는 장면만
      } catch (const srf_nav::PlannerError&) {
        ++no_way;
        continue;
      }
      std::fprintf(out, "%u %d %.4f %.4f %.4f %.4f %.4f %.4f %zu", seed, holding ? 1 : 0, start.x, start.y, start.yaw, goal.x, goal.y, goal.yaw, boxes.size());
      for (int k = 0; k < kBoxes; ++k) {  // 안 쓰는 상자는 미로 밖에 둔다
        const Obstacle box = k < static_cast<int>(boxes.size()) ? boxes[static_cast<std::size_t>(k)] : Obstacle{5.0 + k, 5.0, 0.0};
        std::fprintf(out, " %.4f %.4f %.4f", box.x, box.y, box.yaw);
      }
      std::fprintf(out, " %zu", way.size());
      for (const auto& [x, y] : way) std::fprintf(out, " %.4f %.4f", x, y);
      std::fputc('\n', out);
      ++made, ++written;
    }
  }
  std::fclose(out);
  std::printf("%s: 장면 %d (돌아갈 길이 없어 버린 것 %d)\n", path.c_str(), written, no_way);
}

void write_map(const std::string& path, const srf_nav::Costmap& map) {
  std::FILE* out = std::fopen(path.c_str(), "w");
  if (out == nullptr) throw std::runtime_error("쓸 수 없다: " + path);
  std::fprintf(out, "%d %d %.17g %.17g %.17g\n", map.width, map.height, map.resolution, map.origin_x, map.origin_y);
  for (const int cost : map.costs) std::fprintf(out, "%d ", cost);
  std::fclose(out);
}

void write_plans(const std::string& path, Planner& planner, const srf_simulator::worlds::RecyclingFacilityLayout& layout) {  // 장면 규칙 없이 아무 데나: 끼인 시작 · 막힌 목표 · 없는 길까지
  std::FILE* out = std::fopen(path.c_str(), "w");
  if (out == nullptr) throw std::runtime_error("쓸 수 없다: " + path);
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  const auto spot = [&] { return srf_nav::Pose2{unit(rng) * layout.hall_x, unit(rng) * layout.hall_y, 0.0}; };
  for (int k = 0; k < 300; ++k) {
    std::vector<Obstacle> boxes;
    for (int b = 0; b < kBoxes; ++b) {
      const auto p = spot();
      boxes.push_back({p.x, p.y, (unit(rng) * 2 - 1) * kPi});
    }
    const auto costs = planner.costmap(boxes, k % 2 == 1);
    const auto start = spot(), goal = spot();
    std::vector<std::pair<double, double>> way;
    try {
      way = planner.navfn.create_plan(costs, start, goal);
    } catch (const srf_nav::PlannerError&) {
    }
    std::fprintf(out, "%d %.6f %.6f %.6f %.6f", k % 2, start.x, start.y, goal.x, goal.y);
    for (const int cost : costs.costs) std::fprintf(out, " %d", cost);
    std::fprintf(out, " %zu", way.size());
    for (const auto& [x, y] : way) std::fprintf(out, " %.4f %.4f", x, y);
    std::fputc('\n', out);
  }
  std::fclose(out);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) return std::fprintf(stderr, "쓰는 법: export_world <낼 폴더>\n"), 2;
  qputenv("QT_QPA_PLATFORM", "offscreen");
  QGuiApplication app(argc, argv);
  const std::string out = argv[1], description = RL_RECYCLING_DESCRIPTION;
  SceneConfig scene;
  scene.items = 0, scene.obstacles = kBoxes;
  RecyclingWorld world;
  world.randomize(scene);
  if (world.obstacles().size() != kBoxes) return std::fprintf(stderr, "상자 %d 개를 못 놓았다\n", kBoxes), 1;
  auto* robot = static_cast<WafflePiArm*>(world.add(std::make_unique<WafflePiArm>(false, 1, description + "/urdf/turtlebot3_manipulation.urdf", description + "/srdf/turtlebot3_manipulation.srdf"), world.layout().robot_start));
  robot->set_manual_arm(false);
  robot->set_arm_command({kCruise[0], kCruise[1], kCruise[2], kCruise[3], 0.019});  // 손 열림
  for (int i = 0; i < 400; ++i) world.step(0.01);
  auto& physics = *world.physics();
  char error[1000] = "";
  if (mj_saveXML(physics.spec(), (out + "/world.xml").c_str(), error, sizeof error) != 0) return std::fprintf(stderr, "mj_saveXML: %s\n", error), 1;
  std::FILE* f = std::fopen((out + "/qpos0.txt").c_str(), "w");
  if (f == nullptr) return std::fprintf(stderr, "쓸 수 없다: %s\n", out.c_str()), 1;
  for (int i = 0; i < physics.model()->nq; ++i) std::fprintf(f, "%.9g\n", physics.data()->qpos[i]);
  std::fclose(f);
  // 앱의 계획기와 같은 몸 (engine/robot_body.hpp)
  std::ifstream urdf(description + "/urdf/turtlebot3_manipulation.urdf");
  const std::string text{std::istreambuf_iterator<char>(urdf), {}};
  auto body = rl_recycling::robot_footprint(srf_engine::parse_urdf(text), srf_engine::AppConfig::load(RL_RECYCLING_APP_CONFIG).packages(), kCruise);
  std::array<std::string, 2> footprints;
  footprints[0] = rl_recycling::footprint_string(body);
  body.push_back({kHeldFront, kHeldSide, 0.0}), body.push_back({kHeldFront, -kHeldSide, 0.0});
  footprints[1] = rl_recycling::footprint_string(rl_recycling::convex_hull(body));
  f = std::fopen((out + "/footprint.txt").c_str(), "w");
  if (f == nullptr) return std::fprintf(stderr, "쓸 수 없다: %s\n", out.c_str()), 1;
  std::fprintf(f, "%s\n%s\n", footprints[0].c_str(), footprints[1].c_str());
  std::fclose(f);
  Planner planner(world.truth_map(), footprints);
  write_scenes(out + "/scenes_train.txt", planner, world.layout(), 1, 999, 8);       // 학습 씨
  write_scenes(out + "/scenes_eval.txt", planner, world.layout(), 1000, 1499, 1);    // 고르기 씨
  write_scenes(out + "/scenes_test.txt", planner, world.layout(), 1500, 1999, 1);    // 첫 마지막 숫자 (model_2000 에 이미 썼다)
  write_scenes(out + "/scenes_final.txt", planner, world.layout(), 2000, 2499, 1);   // 이어 배운 정책의 마지막 숫자
  write_scenes(out + "/scenes_compare.txt", planner, world.layout(), 4000, 4499, 1);  // 정책이 아니라 몸 · 정지 모양 같은 설정을 견줄 때
  write_scenes(out + "/scenes_rules.txt", planner, world.layout(), 5000, 5499, 1);    // 상자 규칙 켬 · 끔으로 배운 둘의 마지막 숫자
  write_map(out + "/map.txt", planner.map_costs);
  write_plans(out + "/plans.txt", planner, world.layout());
  write_scenes(out + "/scenes_more.txt", planner, world.layout(), 10000, 11999, 1);  // 어려운 장면 (막힘 · 좁은 출발) 을 골라 모을 밭. 미션 비교 씨 3000 대는 여기서 만들지 않는다
  return 0;
}
