#pragma once

// 프로젝트 3 분리수거 미션 월드: 시설 (srf_simulator::worlds::RecyclingFacilityWorld — 미로 · 수거함 · 박스) 을 상속해 물품 (캔·페트·종이) 을 더한다.
//   미션 물품은 미로 안 임의 위치·방향 (시드 재현).
//   진실 판정: 물품마다 어디 있는지(작업 영역·들림·어느 수거함·바닥), 낙하 기록 (시설의 벽·박스 감점은 시설이 센다).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <set>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/worlds/recycling_facility_world.hpp"

namespace rl_recycling::sim {

// 미션 분류: 캔·페트·종이가 대상. Unknown = 분류가 불확실한 복합 재질, Other = 대상이 아닌 것(유리·비닐·스티로폼).
enum class Category { Can, Pet, Paper, Unknown, Other };
enum class Scene { Normal, Multi, Ambiguous, Absent };

const char* category_name(Category category);  // "can" | "pet" | "paper" | "unknown" | "other"
std::optional<Category> parse_category(const std::string& text);
const char* scene_name(Scene scene);
std::optional<Scene> parse_scene(const std::string& text);

struct SceneConfig {
  Scene scene = Scene::Normal;
  std::optional<Category> target;  // 지시 대상 종류 (없으면 "전부 분리수거")
  int items = 3;                   // 미션 물품 수 (비대상 제외) — 기본은 캔·페트·종이팩 하나씩 (4 면 넷째가 무작위라 같은 종류가 둘 나왔다)
  std::uint32_t seed = 42;
  double lying_ratio = 0.5;        // 원기둥 물품이 누워 있을 확률
  int obstacles = -1;              // 임의로 놓이는 장애물(골판지 상자 벽) 수. -1 = seed 로 1~3개
  double rolling_resistance = 0.0;   // 물품이 카펫을 구를 때의 저항 (구름 저항 계수, 0 = 끔): 원통을 카펫에 굴려 감속으로 잰 값이 0.0177 (PocketLab, 릴은 0.0135)
  int bin_capacity = 5;            // 수거함이 "꽉 참"이 되는 개수 (truth 의 bins[].full)
};

// 그려지는 월드 물체 (물품).
class VisualObject : public srf_simulator::WorldObject {
 public:
  virtual void add_render(std::vector<srf_simulator::render::Instance>& out, double time) const = 0;
};

// 재활용품. 보이는 모양은 여러 부품 메시(텍스처 재질)이고, 3D 물리(MuJoCo)에서는 그 부품마다의 볼록 껍질이 충돌 형상이다.
class RecyclableItem final : public VisualObject {
 public:
  struct Part {
    std::shared_ptr<const srf_simulator::render::Mesh> mesh;
    srf_simulator::render::Pose offset;  // 물품 기준 (아래면 중심이 원점, 서 있는 자세)
    srf_simulator::render::Material material;
  };

  int id = 0;
  Category category = Category::Can;
  bool lying = false;
  bool can_lie = false;    // 원기둥·우유팩이 눕는다 (우유팩은 네 면 중 어느 면으로든)
  double lay_thin = 0.0, lay_wide = 0.0;  // 모난 물품이 누울 때 바닥에 닿는 두께: roll 0·180° 면 lay_thin, 90·270° 면 lay_wide (0 이면 원기둥)
  double lay_roll = 0.0;   // 누웠을 때 긴 축을 도는 각 (rad)
  double length = 0.1;     // 서 있을 때 높이 (누우면 바닥 길이)
  double diameter = 0.05;  // 굵기 (상자는 한 변)
  double rolling_resistance = 0.0;  // SceneConfig 의 값
  std::string variant;     // 예: "can/coca_cola_250ml", "pet/water", "paper/choco_emong_190ml", "other/glass_bottle_brown"
  std::vector<Part> parts;

  // 병 안의 액체 (0 = 빔, 1 = 몸통 가득). 서 있으면 바닥에서 쌓이고, 누우면 수평 수면이 월드 아래쪽에 고인다.
  double fill = 0.0;
  double fill_radius = 0.0;   // 액체가 차는 안쪽 반지름
  double fill_start = 0.0;    // 몸통 아래 z (서 있을 때)
  double fill_length = 0.0;   // 몸통 길이
  srf_simulator::render::Material fill_material;

  // 낙하 기록 (그리퍼에서 놓인 높이·위치)
  bool was_held = false;
  int releases = 0;
  double last_release_height = 0.0;
  bool dropped = false;  // 수거함 밖에서 3 cm 넘게 떨어짐
  double fall_speed = 0.0;

  [[nodiscard]] std::string kind() const override { return "recyclable"; }
  void tick(double time, double dt) override;
  void sync(const srf_simulator::Physics& physics) override;  // 몸 자세 → pose(중심)·z(아래 끝)·lying
  void add_body(srf_simulator::Physics& physics) const;      // 부품 볼록 껍질 + 실제 무게 (빈 통 + 든 액체)
  // 지금 필드(pose·lying·lay_roll) 대로 놓을 몸 자세 (몸 원점 = 물품 가운데: 아래면 중심에서 축으로 length/2)
  [[nodiscard]] srf_simulator::Pose3D rest_pose() const;
  bool synced = false;    // 물리 자세를 받았다 (world_pose 가 물리 자세를 쓴다)
  double center_z = 0.0;  // 몸 원점 높이
  void add_render(std::vector<srf_simulator::render::Instance>& out, double time) const override;
  [[nodiscard]] srf_simulator::render::Pose world_pose() const;

  // 찌그러짐 (MuJoCo 연성 껍질 — add_body): 캔 · PET · 종이팩은 속심 (최대로 찌그러진 크기) + 노드 8 개가 움직이는 껍질 (flex, trilinear).
  //   노드 n = i·4 + j·2 + k (i: x 쪽, j: y 쪽, k: z 쪽 모서리) 의 변위 (몸 기준, m), 축마다 [n·3 + 축]
  std::array<double, 24> dent{};    // 남은 (소성) 변위 = 노드 스프링 기준점. 항복을 넘게 눌리면 그만큼 남는다
  std::array<double, 24> squash{};  // 지금 변위 (dent 포함) — sync 가 채운다, add_render 가 메시를 그만큼 휜다
  [[nodiscard]] bool soft() const;

 private:
  mutable std::array<double, 3> node_lo_{}, node_hi_{};                  // 노드 상자 (몸 기준)
  mutable std::vector<std::shared_ptr<const srf_simulator::render::Mesh>> warped_;       // 찌그러진 부품 메시
  mutable std::array<double, 24> warped_for_{};                           // warped_ 를 만든 squash
  const void* node_model_ = nullptr;                                      // node_qpos_ 를 찾은 mjModel (다시 컴파일하면 바뀐다)
  std::array<int, 24> node_qpos_{};

  mutable std::shared_ptr<const srf_simulator::render::Mesh> fill_axis_mesh_;  // 들렸을 때 병 몸통에 붙은 액체 (축 방향 원기둥)
  mutable std::shared_ptr<const srf_simulator::render::Mesh> fill_mesh_;        // 서 있을 때 액체 (5각 기둥)
  mutable std::shared_ptr<const srf_simulator::render::Mesh> fill_lying_mesh_;  // 누웠을 때 액체 (아래쪽에 고인 직육면체)

 public:
};

// 물품 모양을 만든다 (종류에 맞는 여러 변형 중 하나). items.cpp
void build_item(RecyclableItem& item, std::mt19937& rng);

class RecyclingWorld final : public srf_simulator::worlds::RecyclingFacilityWorld {
 public:
  explicit RecyclingWorld(srf_simulator::worlds::RecyclingFacilityLayout layout = {});

  // 미션 물품을 지우고 장면 설정대로 새로 놓는다 (박스는 장면 설정의 수만큼 시설 쪽에서 다시 놓는다). 시뮬레이션 스레드에서 부른다.
  void randomize(const SceneConfig& config);

  // 사람이 손으로 물품을 고친다 (viz 에서 Ctrl+드래그 · 시뮬레이션 스레드에서 부른다). 로봇이 들고 있는 물품은 안 건드린다.
  bool move_item(int id, double x, double y);
  bool remove_item(int id);
  int add_item(Category category, double x, double y);  // 새 물품 번호, 못 놓으면 0
  // 들어 올리기: hold=true 인 동안은 그 높이에 떠 있고 (물리·충돌 제외), 놓으면 (hold=false) 중력으로 떨어진다
  bool lift_item(int id, double z, bool hold);
  bool rotate_item(int id, double yaw);
  bool tip_item(int id, bool lying);  // 눕히기 / 세우기 (눕는 물품만: 원기둥·우유팩). 바닥에 닿는 크기가 바뀐다

  [[nodiscard]] const SceneConfig& scene() const { return scene_; }
  [[nodiscard]] std::vector<const RecyclableItem*> items() const;
  [[nodiscard]] const srf_simulator::worlds::BinSpec* bin_containing(const RecyclableItem& item) const;
  [[nodiscard]] std::string truth_json(double time) const;
  // 렌더링용: 미로·수거함·상자 (시설) 다음에 물품. opaque = 진실 뷰
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool opaque = false) const override;

  // 미션 배치에서 만든 마커·구역 (작업 영역·수거함·태그·접근 자세·감속 구역) — 학습 데이터 라벨에 쓴다 (지도 마커는 artifacts/rl_recycling/maps)
  [[nodiscard]] srf_engine::msgs::MapMarkers default_markers() const;

  // 수거함마다 든 물품 수 (--bin-capacity 넘으면 full)
  struct BinStatus {
    Category category = Category::Can;
    int count = 0;
    int capacity = 0;
    bool full = false;
  };
  [[nodiscard]] std::vector<BinStatus> bin_status() const;

 private:
  void place_items(const std::vector<Category>& list, std::mt19937& rng);
  [[nodiscard]] int count_in(const srf_simulator::worlds::BinSpec& bin) const;
  RecyclableItem* find_item(int id);
  void forget_item_body(const RecyclableItem& item);  // 물품을 지우기 전에 물리 몸도 지운다
  void place_item_body(RecyclableItem& item);          // 필드대로 몸을 놓는다 (속도 0)

  int next_item_id_ = 1;
  int next_item_body_ = 0;  // 물품 물리 몸 이름 번호
  SceneConfig scene_;
  std::set<int> manual_hold_;  // 사람이 Shift+끌기로 띄워 둔 물품 (로봇이 든 것과 구분한다)
};

}  // namespace rl_recycling::sim
