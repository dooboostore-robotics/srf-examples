#pragma once
// 분리수거 시설 월드 (2.4 × 2.0 m 미로, MuJoCo 물리): 월드 파일 configs/worlds/recycling-facility.yaml (srf-simulator 의 시설: 카펫 · 테이프 · 아크릴 벽판 · 기둥 · 수거함 3개. 그리고 로봇) + 골판지 상자 (장애물).
//   미션 (물품 · 분류 · 채점 · 장면) 은 이 월드를 상속한 RecyclingWorld 가 채운다.
//   진실 판정: 로봇 몸이 박스 · 벽에 닿은 횟수 (감점), 벽 · 설비의 점유 지도.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/world.hpp"

namespace srf_recycling_ws::sim {

struct Rect {
  double min_x = 0.0;
  double min_y = 0.0;
  double max_x = 0.0;
  double max_y = 0.0;
  [[nodiscard]] bool contains(double x, double y, double margin = 0.0) const {
    return x >= min_x + margin && x <= max_x - margin && y >= min_y + margin && y <= max_y - margin;
  }
  [[nodiscard]] double center_x() const { return (min_x + max_x) / 2; }
  [[nodiscard]] double center_y() const { return (min_y + max_y) / 2; }
};

// 수거함 한 개: 이름 (앱이 종류로 읽는다, 예 "can") · 안쪽 중심 (x, y) · 안쪽 크기 · 높이 (실측 바깥 195 × 245 × 160 mm, 벽 3.1 mm)
struct BinSpec {
  std::string name;
  double x = 0.0;  // 안쪽 중심
  double y = 0.0;
  double inner_x = 0.1888;  // 안쪽 깊이
  double inner_y = 0.2388;  // 안쪽 폭
  double height = 0.16;
  double wall = 0.0031;  // 벽 두께 (실측 3.1 mm)
  [[nodiscard]] Rect inner() const { return {x - inner_x / 2, y - inner_y / 2, x + inner_x / 2, y + inner_y / 2}; }
};

// 미로의 벽판 하나 (중심선 양 끝점, m).
struct WallSeg {
  double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
};

// 수거함에 붙이는 AprilTag (tag36h11). 텍스처는 srf-simulator data/textures/apriltag_36h11_<id>.png
struct TagSpec {
  int id = 0;
  double x = 0.0, y = 0.0, z = 0.0;
  double yaw = 0.0;      // 태그가 바라보는 방향 (법선)
  double size = 0.10;    // 흰 여백까지 한 변
};

// 시설 배치 (원점은 테이프 외곽 왼쪽 아래): 미션이 쓰는 숫자. 물건은 월드 파일이 놓는다 — 출발 자리 · 수거함 · 태그 · 옮긴 벽은 월드를 만들 때 그 파일에서 고쳐 적는다. 처음 값: 바깥 벽 12장 + 안쪽 칸막이 2장 + 기둥 14개. 출발 구역에서 +X 로 출발하고, 동쪽 벽 앞에 수거함 3개.
struct RecyclingFacilityLayout {
  double hall_x = 2.4;
  double hall_y = 2.0;
  double wall_height = 0.30;   // 벽판 높이 (가정 — 실제 판 높이를 알면 바꾼다)
  double wall_thickness = 0.012;
  double pillar_size = 0.04;
  Rect robot_cell{0.10, 0.10, 0.75, 0.90};  // 출발 구역 (연두색 바닥)
  Rect work_area{0.12, 0.12, 2.05, 1.88};   // 물품이 흩뿌려지는 미로 안쪽 (출발 구역·벽 주변은 앱이 뺀다)
  srf_engine::msgs::Pose2D robot_start{0.55, 0.55, 0.0};
  srf_engine::msgs::Pose2D work_approach{1.10, 0.55, 0.0};  // 물품 찾으러 가는 첫 자리. 출발 자리와 0.35 m 넘게 떨어져야 "근처 마커"가 둘로 헷갈리지 않는다
  std::vector<WallSeg> walls{
      {0.075, 0.05, 0.82, 0.05}, {0.82, 0.05, 1.575, 0.05}, {1.575, 0.05, 2.325, 0.05},      // 남 S1~S3
      {0.075, 1.95, 0.82, 1.95}, {0.82, 1.95, 1.575, 1.95}, {1.575, 1.95, 2.325, 1.95},      // 북 N1~N3
      {0.075, 0.05, 0.075, 0.80}, {0.075, 0.80, 0.075, 1.20}, {0.075, 1.20, 0.075, 1.95},    // 서 W1~W3
      {2.325, 0.05, 2.325, 0.80}, {2.325, 0.80, 2.325, 1.20}, {2.325, 1.20, 2.325, 1.95},    // 동 E1~E3
      {0.82, 1.95, 0.82, 1.55},                                                                 // 안쪽 I2 (북쪽에서 내려온다)
      {1.575, 0.05, 1.575, 0.455},                                                              // 안쪽 I1 (남쪽에서 올라온다)
  };
  std::vector<std::pair<double, double>> pillars{
      {0.075, 0.05}, {0.82, 0.05}, {1.575, 0.05}, {2.325, 0.05}, {0.075, 1.95}, {0.82, 1.95}, {1.575, 1.95}, {2.325, 1.95},
      {0.075, 0.80}, {0.075, 1.20}, {2.325, 0.80}, {2.325, 1.20}, {0.82, 1.55}, {1.575, 0.455},
  };
  // 수거함: 동쪽 벽 앞 (E1 캔 · E2 페트 · E3 종이). 이름은 앱의 분류 이름과 같다.
  std::vector<BinSpec> bins{
      {"can", 2.20, 0.50, 0.1888, 0.2388, 0.16},
      {"pet", 2.20, 1.00, 0.1888, 0.2388, 0.16},
      {"paper", 2.20, 1.50, 0.1888, 0.2388, 0.16},
  };
  // AprilTag (tag36h11): 수거함 안쪽 뒷벽(동쪽) 가운데 위쪽, 서쪽(수거함 입구 쪽)을 본다. ID 30 캔 · 31 페트병 · 32 종이팩
  std::vector<TagSpec> tags{
      {30, 2.2939, 0.50, 0.10, 3.14159265358979323846, 0.057},
      {31, 2.2939, 1.00, 0.10, 3.14159265358979323846, 0.057},
      {32, 2.2939, 1.50, 0.10, 3.14159265358979323846, 0.057},
  };

  std::vector<Rect> others;  // 월드 파일에서 더하거나 옮긴 것의 발자국 (처음에는 없다)

  // 점 (x,y) 에서 벽판·기둥·바깥 경계까지 가장 가까운 거리 (m). 물체를 놓을 자리 검사에 쓴다.
  [[nodiscard]] double wall_clearance(double x, double y) const {
    double best = std::min({x, y, hall_x - x, hall_y - y});
    for (const auto& w : walls) {
      const double dx = w.x1 - w.x0, dy = w.y1 - w.y0;
      const double t = std::clamp(((x - w.x0) * dx + (y - w.y0) * dy) / (dx * dx + dy * dy), 0.0, 1.0);
      best = std::min(best, std::hypot(x - (w.x0 + t * dx), y - (w.y0 + t * dy)));
    }
    for (const auto& r : others) best = std::min(best, std::hypot(std::max({r.min_x - x, x - r.max_x, 0.0}), std::max({r.min_y - y, y - r.max_y, 0.0})));
    return best;
  }
};

class RecyclingFacilityWorld : public srf_simulator::World, public srf_simulator::render::SceneSource {
 public:
  // file: 월드 파일 (비면 configs/worlds/recycling-facility.yaml), app_config: package:// 를 푸는 app.yaml (비면 configs/app.yaml)
  explicit RecyclingFacilityWorld(const std::string& file = {}, const std::string& app_config = {});

  // 월드 파일의 로봇. 월드에는 부르는 쪽이 넣는다 (장면을 흩뿌린 뒤에: 씨마다의 배치와 물리 번호가 그대로이게)
  [[nodiscard]] const srf_simulator::ObjectConfig& robot_body() const { return robot_body_; }
  [[nodiscard]] const srf_simulator::RobotConfig& robot_config() const { return robot_; }

  [[nodiscard]] const RecyclingFacilityLayout& layout() const { return layout_; }

  // 박스: 20.5 x 20.5 cm, 두께 7 cm 골판지 상자를 세워 둔다. 물체처럼 아무 방향으로 놓이고, 밀면 밀리고 돈다.
  //   박스 = 월드 물체 (cardboard_box.yaml, 물리 몸 · 끌기 · 돌리기 · 그리기를 Solid 가 한다). Obstacle 은 그 자리를 읽기만 하는 요약.
  static constexpr double kObstacleWidth = 0.205, kObstacleThickness = 0.07, kObstacleHeight = 0.205;
  struct Obstacle {
    double x = 0.0, y = 0.0;
    double yaw = 0.0;  // 넓은 면(20.5 cm)이 향하는 방향 (rad)
    [[nodiscard]] static constexpr double half_w() { return kObstacleWidth / 2; }
    [[nodiscard]] static constexpr double half_t() { return kObstacleThickness / 2; }
    // 점 (px, py) 에서 상자 바깥면까지 거리 (안쪽이면 0)
    [[nodiscard]] double distance(double px, double py) const {
      const double c = std::cos(yaw), s = std::sin(yaw);
      const double lx = c * (px - x) + s * (py - y), ly = -s * (px - x) + c * (py - y);
      return std::hypot(std::max(std::abs(lx) - half_w(), 0.0), std::max(std::abs(ly) - half_t(), 0.0));
    }
  };
  [[nodiscard]] const std::vector<Obstacle>& obstacles() const { return obstacle_view_; }
  static constexpr int kObstacleIdBase = 10000;  // 렌더 물체 번호: 물체는 1.., 박스는 10000 + 순번
  void add_obstacle_instances(std::vector<srf_simulator::render::Instance>& out) const;  // 골판지 상자 (물체와 따로 그려 가려짐 계산에 쓴다)
  bool add_obstacle(double x, double y, double yaw = 0.0);
  bool remove_obstacle(int index);
  bool move_obstacle(int index, double x, double y);
  bool rotate_obstacle(int index, double yaw);
  bool lift_obstacle(int index, double z);         // 들어 올린 높이에 놓는다 (놓으면 물리로 떨어진다)
  bool tip_obstacle(int index, bool lying);        // 넓은 면이 바닥에 닿게 눕히기 / 세우기
  // 박스를 count 개 놓는다 (앞 것은 지운다): 벽 · 기둥 · 다른 박스 · 수거함 앞 · 로봇 자리에서 떨어진 임의 자리, seed 는 rng 에서 뽑는다
  void place_obstacles(int count, std::mt19937& rng);
  [[nodiscard]] int obstacle_collisions() const { return obstacle_collisions_; }  // 로봇 몸이 박스에 부딪힌 횟수 (감점)
  [[nodiscard]] int wall_collisions() const { return wall_collisions_; }          // 로봇 몸이 벽 · 기둥 · 수거함에 부딪힌 횟수 (감점)

  // 시뮬레이터 진실 지도 (벽·설비를 resolution 칸으로) — SLAM 대신 연습용. 실물은 SLAM으로 만든다.
  [[nodiscard]] srf_engine::msgs::OccupancyGrid truth_map(double resolution = 0.05) const;

  // 렌더: 바닥 · 테이프 · 벽 · 수거함 · 박스 (opaque = 진실 뷰: 투명 재질도 불투명하게)
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool opaque = false) const override;

 protected:
  void after_step() override;  // 물리 뒤: 박스 자리를 받아 오고, 로봇 몸이 박스·벽에 새로 닿으면 감점
  // out 의 from 번째부터의 그림 재질을 불투명하게 (투명 PET 같은 것도 뒤가 안 비친다 — 접촉 그림자 판은 그대로)
  static void make_opaque(std::vector<srf_simulator::render::Instance>& out, std::size_t from);
  void reset_collision_counts();  // 감점 · 닿음 기록을 지운다 (새 장면을 놓을 때)
  // 지금 로봇 자리에서 r 밖인가 (로봇 몸 위에 물체를 놓지 않는다)
  [[nodiscard]] bool clear_of_robot(double x, double y, double r) const;

 private:
  explicit RecyclingFacilityWorld(const srf_simulator::WorldConfig& config);
  void add_box(unsigned seed, double x, double y, double yaw);  // 월드에 박스 물체를 더한다
  void remove_box(std::size_t index);                                                   // 박스 물체와 그 물리 몸을 지운다
  void refresh_obstacle_view();                                                         // obstacle_view_ = 박스들의 지금 자리

  RecyclingFacilityLayout layout_;
  srf_simulator::ObjectConfig robot_body_;
  srf_simulator::RobotConfig robot_;
  std::vector<srf_simulator::render::Instance> static_instances_;
  std::vector<srf_simulator::Solid*> obstacles_;  // 월드의 박스 물체 (월드가 가진다)
  std::vector<Obstacle> obstacle_view_;
  std::set<std::string> box_touch_;  // 로봇이 닿은 것 중 박스 몸 이름
  std::map<std::string, std::string> touch_link_;  // 닿은 대상 → 닿은 로봇 링크 (진단 로그)
  std::map<std::string, double> last_touch_;  // 로봇 몸이 박스·벽에 마지막으로 닿은 시각 (새로 닿을 때만 센다)
  int obstacle_collisions_ = 0;
  int wall_collisions_ = 0;
  int next_box_serial_ = 0;
  std::vector<Rect> fixed_;            // 지도에 그릴 고정 구조물 (벽 · 기둥 · 수거함, 높이 5 cm 넘는 것) 의 발자국
};

}  // namespace srf_recycling_ws::sim
