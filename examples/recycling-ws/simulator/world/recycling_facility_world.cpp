#include "world/recycling_facility_world.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <stdexcept>

#include "srf_engine/app_config.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/robot.hpp"

namespace srf_recycling_ws::sim {

namespace {
constexpr double kPi = 3.14159265358979323846;

srf_simulator::WorldConfig facility(const std::string& file, const std::string& app_config) {
  const std::string app = app_config.empty() ? SRF_RECYCLING_WS_APP_CONFIG : app_config;
  return srf_simulator::WorldConfig::load(file.empty() ? (std::filesystem::path(SRF_RECYCLING_WS_APP_CONFIG).parent_path() / "worlds" / "recycling-facility.yaml").string() : file,
                                          srf_simulator::with_simulator_package(srf_engine::AppConfig::load(app).packages()));
}

// 로봇을 뺀 물건들
srf_simulator::WorldConfig things(srf_simulator::WorldConfig config) {
  for (const auto& robot : config.robots) std::erase_if(config.objects, [&](const auto& object) { return object.name == robot.object; });
  config.robots.clear();
  return config;
}
}  // namespace

RecyclingFacilityWorld::RecyclingFacilityWorld(const std::string& file, const std::string& app_config) : RecyclingFacilityWorld(facility(file, app_config)) {}

RecyclingFacilityWorld::RecyclingFacilityWorld(const srf_simulator::WorldConfig& config) : World(things(config)) {
  if (config.robots.size() != 1) throw std::runtime_error(config.path + ": robots 에 로봇이 하나 있어야 한다");
  robot_ = config.robots.front();
  robot_body_ = *std::find_if(config.objects.begin(), config.objects.end(), [this](const auto& object) { return object.name == robot_.object; });
  layout_.robot_start = {robot_body_.pose.x, robot_body_.pose.y, robot_body_.pose.yaw};
  std::vector<srf_simulator::RobotVisual> visuals;
  for (const auto& object : objects()) object->visuals(visuals);
  srf_simulator::render::add_visual_instances(visuals, -1, static_instances_);
  for (std::size_t i = 0; i < layout_.bins.size(); ++i) {  // 수거함의 자리는 파일대로. 태그는 수거함에 붙어 있다
    auto& bin = layout_.bins[i];
    const auto* object = find(bin.name);
    if (object == nullptr || std::abs(object->pose.theta) > 0.001) throw std::runtime_error(config.path + ": 수거함 " + bin.name + (object == nullptr ? " 이 없다" : " 은 돌릴 수 없다 (yaw: 0)"));
    layout_.tags[i].x += object->pose.x - bin.x, layout_.tags[i].y += object->pose.y - bin.y;
    bin.x = object->pose.x, bin.y = object->pose.y;
  }
  for (const auto& object : objects()) object->tick(0.0, 0.0);  // 물건은 첫 걸음에 물리에 붙는다: 벽 · 기둥 · 수거함의 발자국을 지금 읽으려고 시간을 안 흘리고 붙인다
  std::string error;
  if (!physics()->compile(error)) throw std::runtime_error("[recycling_world] MuJoCo 컴파일 실패: " + error);
  const mjModel* m = physics()->model();
  for (int g = 0; g < m->ngeom; ++g) {  // 고정 물건의 형상은 월드 몸에 직접 붙어 있다
    if (m->geom_bodyid[g] != 0 || m->geom_contype[g] == 0 || m->geom_type[g] != mjGEOM_BOX) continue;
    mjtNum r[9];
    mju_quat2Mat(r, m->geom_quat + 4 * g);
    const mjtNum *at = m->geom_pos + 3 * g, *half = m->geom_size + 3 * g;
    const auto reach = [&](int axis) { return std::abs(r[3 * axis]) * half[0] + std::abs(r[3 * axis + 1]) * half[1] + std::abs(r[3 * axis + 2]) * half[2]; };
    if (at[2] + reach(2) > 0.05) fixed_.push_back({at[0] - reach(0), at[1] - reach(1), at[0] + reach(0), at[1] + reach(1)});
  }
  // 파일에서 옮기거나 지운 벽은 빼고, 옮긴 벽과 더한 물건은 그 발자국을 피한다 (물품 · 상자를 흩뿌릴 때)
  const auto middle = [](const WallSeg& w) { return std::pair{(w.x0 + w.x1) / 2, (w.y0 + w.y1) / 2}; };
  const auto close = [](const Rect& r, double x, double y, double reach) { return std::hypot(r.center_x() - x, r.center_y() - y) < reach; };
  for (const auto& r : fixed_) {
    if (std::none_of(layout_.walls.begin(), layout_.walls.end(), [&](const auto& w) { return close(r, middle(w).first, middle(w).second, 0.01); }) &&
        std::none_of(layout_.pillars.begin(), layout_.pillars.end(), [&](const auto& p) { return close(r, p.first, p.second, 0.05); }) &&
        std::none_of(layout_.bins.begin(), layout_.bins.end(), [&](const auto& b) { return close(r, b.x, b.y, 0.2); }))
      layout_.others.push_back(r);
  }
  std::erase_if(layout_.walls, [&](const auto& w) { return std::none_of(fixed_.begin(), fixed_.end(), [&](const auto& r) { return close(r, middle(w).first, middle(w).second, 0.01); }); });
  for (const auto& object : objects())
    if (!object->is_static) layout_.others.push_back({object->pose.x - object->radius, object->pose.y - object->radius, object->pose.x + object->radius, object->pose.y + object->radius});
}

void RecyclingFacilityWorld::place_obstacles(int count, std::mt19937& rng) {
  while (!obstacles_.empty()) remove_box(obstacles_.size() - 1);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  const auto& area = layout_.work_area;
  for (int i = 0; i < count; ++i) {
    for (int attempt = 0; attempt < 300; ++attempt) {
      const unsigned seed = static_cast<unsigned>(rng());
      const double yaw = (unit(rng) * 2 - 1) * kPi;  // 다른 물품처럼 아무 방향
      const double x = area.min_x + unit(rng) * (area.max_x - area.min_x);
      const double y = area.min_y + unit(rng) * (area.max_y - area.min_y);
      bool ok = layout_.wall_clearance(x, y) > 0.30 && !layout_.robot_cell.contains(x, y, -0.25) && clear_of_robot(x, y, 0.45);
      for (const auto& bin : layout_.bins) ok = ok && std::hypot(x - bin.x, y - bin.y) > 0.55;
      for (const auto* other : obstacles_) ok = ok && std::hypot(x - other->pose.x, y - other->pose.y) > 0.45;
      if (!ok) continue;
      add_box(seed, x, y, yaw);
      break;
    }
  }
  refresh_obstacle_view();
}

void RecyclingFacilityWorld::reset_collision_counts() {
  obstacle_collisions_ = 0;
  wall_collisions_ = 0;
  last_touch_.clear();
}

// 지금 로봇 자리에서 r 밖인가 — 재배치는 로봇을 출발 칸으로 옮기지 않는다 (지난 미션이 끝난 자리에 있다).
bool RecyclingFacilityWorld::clear_of_robot(double x, double y, double r) const {
  for (const auto& object : objects()) {
    if (dynamic_cast<const srf_simulator::SimulatorRobot*>(object.get()) != nullptr && std::hypot(object->pose.x - x, object->pose.y - y) < r) return false;
  }
  return true;
}

void RecyclingFacilityWorld::add_box(unsigned seed, double x, double y, double yaw) {
  const auto file = [](const std::string& name) { return srf_simulator::ObjectConfig::load("package://srf_simulator/objects/" + name + ".yaml", srf_simulator::with_simulator_package({})); };
  static const auto whole = file("cardboard_box"), crushed = file("cardboard_box_crushed");  // 한 번만 읽는다
  auto config = seed % 4U == 0U ? crushed : whole;                                            // 넷 중 하나는 찌그러진 상자
  config.seed = srf_simulator::Seed{seed};
  auto box = std::make_unique<srf_simulator::Solid>(config);
  obstacles_.push_back(box.get());
  add(std::move(box), srf_engine::msgs::Pose2D{x, y, yaw});
}

void RecyclingFacilityWorld::remove_box(std::size_t index) {
  remove(obstacles_[index]);
  obstacles_.erase(obstacles_.begin() + static_cast<std::ptrdiff_t>(index));
}

void RecyclingFacilityWorld::refresh_obstacle_view() {
  obstacle_view_.clear();
  for (const auto* box : obstacles_) obstacle_view_.push_back({box->pose.x, box->pose.y, box->pose.theta});
}

bool RecyclingFacilityWorld::rotate_obstacle(int index, double yaw) {  // 다른 물건과 같다: Solid::move_to (몸을 그 자리 · 방향으로)
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  auto* box = obstacles_[static_cast<std::size_t>(index)];
  box->move_to({box->pose.x, box->pose.y, yaw}, 0.0);
  refresh_obstacle_view();
  return true;
}

bool RecyclingFacilityWorld::move_obstacle(int index, double x, double y) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  auto* box = obstacles_[static_cast<std::size_t>(index)];
  box->move_to({x, y, box->pose.theta}, 0.0);
  refresh_obstacle_view();
  return true;
}

bool RecyclingFacilityWorld::lift_obstacle(int index, double z) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  auto* box = obstacles_[static_cast<std::size_t>(index)];
  box->move_to(box->pose, std::max(0.0, z));
  return true;
}

bool RecyclingFacilityWorld::tip_obstacle(int index, bool lying) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  auto* box = obstacles_[static_cast<std::size_t>(index)];
  if (!lying) {  // 세우기: 지금 방향 그대로 바로 선다
    box->move_to(box->pose, 0.0);
    return true;
  }
  auto& physics = *this->physics();
  if (box->body.empty() || physics.body(box->body) < 0) return false;
  // 눕히기: 넓은 면이 바닥에 닿게 — 몸 원점 (바닥 가운데) 둘레로 x 축을 90° 돌리고, 두께 반만큼 띄운다
  const double cy = std::cos(box->pose.theta / 2), sy = std::sin(box->pose.theta / 2), c = std::cos(kPi / 4), s = std::sin(kPi / 4);
  srf_simulator::Pose3D placed;
  placed.x = box->pose.x, placed.y = box->pose.y, placed.z = kObstacleThickness / 2 + 0.002;
  placed.q = {cy * c, cy * s, sy * s, sy * c};
  physics.place(box->body, placed);
  return true;
}

bool RecyclingFacilityWorld::remove_obstacle(int index) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  remove_box(static_cast<std::size_t>(index));
  refresh_obstacle_view();
  return true;
}

bool RecyclingFacilityWorld::add_obstacle(double x, double y, double yaw) {
  add_box(static_cast<unsigned>(next_box_serial_++) * 7919U, x, y, yaw);
  refresh_obstacle_view();
  return true;
}

void RecyclingFacilityWorld::add_obstacle_instances(std::vector<srf_simulator::render::Instance>& out) const {
  std::vector<srf_simulator::RobotVisual> visuals;
  for (std::size_t i = 0; i < obstacles_.size(); ++i) {
    visuals.clear();
    obstacles_[i]->visuals(visuals);
    srf_simulator::render::add_visual_instances(visuals, kObstacleIdBase + static_cast<int>(i), out);
  }
}

void RecyclingFacilityWorld::after_step() {
  const auto* physics = this->physics();
  if (physics == nullptr || physics->model() == nullptr) return;
  refresh_obstacle_view();  // 박스가 밀린 자리 (몸 자세는 Solid 가 받아 온다)
  // 감점: 로봇 몸 (팔 끝·그리퍼·손목 카메라 빼고) 이 박스·벽·기둥·회수통에 새로 닿을 때마다 1회.
  //   그리퍼로 일부러 미는 것은 감점이 아니다 (규칙)
  const mjModel* m = physics->model();
  const mjData* d = physics->data();
  static const std::set<std::string> kArmTip{"link5", "gripper_left_link", "gripper_right_link", "wrist_bracket",
                                             "camera_link", "end_effector_link"};
  std::set<std::string> now;
  const int floor = mj_name2id(m, mjOBJ_GEOM, "floor");
  for (int c = 0; c < d->ncon; ++c) {
    const int g1 = d->contact[c].geom[0], g2 = d->contact[c].geom[1];
    if (g1 < 0 || g2 < 0) continue;  // 물품 껍질 (flex) 접촉: 박스 · 벽 감점과 상관없다
    for (const auto& [robot_geom, other_geom] : {std::pair{g1, g2}, std::pair{g2, g1}}) {
      if (m->geom_group[robot_geom] != srf_simulator::kRobotGroup || other_geom == floor) continue;
      if (m->geom_group[other_geom] == srf_simulator::kRobotGroup) continue;
      const char* link = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[robot_geom]);
      if (link != nullptr && kArmTip.count(link)) continue;
      const int other_body = m->geom_bodyid[other_geom];
      const char* name = mj_id2name(m, mjOBJ_BODY, other_body);
      const std::string what = other_body == 0 ? "wall" + std::to_string(other_geom) : (name ? name : "");
      const bool is_box = std::any_of(obstacles_.begin(), obstacles_.end(), [&what](const auto* box) { return box->body == what; });
      if (is_box || other_body == 0) {
        if (is_box) box_touch_.insert(what);
        now.insert(what);
        touch_link_[what] = link ? link : "?";  // 진단: 어느 로봇 링크가 닿았나
      }
    }
  }
  // 접촉은 스텝마다 붙었다 떨어졌다 한다 → 0.5 s 넘게 떨어졌다가 다시 닿을 때만 새로 센다
  for (const auto& what : now) {
    const auto last = last_touch_.find(what);
    const bool fresh = last == last_touch_.end() || time() - last->second > 0.5;
    last_touch_[what] = time();
    if (!fresh) continue;
    if (box_touch_.count(what)) {
      ++obstacle_collisions_;
      std::fprintf(stderr, "[recycling_world] 로봇 몸(%s)이 박스(%s)에 부딪힘 (박스 %d회 · 벽 %d회 — 감점)\n", touch_link_[what].c_str(), what.c_str(),
                   obstacle_collisions_, wall_collisions_);
    } else {
      ++wall_collisions_;
      std::fprintf(stderr, "[recycling_world] 로봇 몸(%s)이 벽·회수통(%s)에 부딪힘 (박스 %d회 · 벽 %d회 — 감점)\n", touch_link_[what].c_str(), what.c_str(),
                   obstacle_collisions_, wall_collisions_);
    }
  }
}

srf_engine::msgs::OccupancyGrid RecyclingFacilityWorld::truth_map(double resolution) const {
  srf_engine::msgs::OccupancyGrid grid;
  grid.header = srf_engine::msgs::Header{0.0, "map"};
  const double margin = 0.5;
  grid.info.resolution = resolution;
  grid.info.width = static_cast<std::uint32_t>(std::ceil((layout_.hall_x + 2 * margin) / resolution));
  grid.info.height = static_cast<std::uint32_t>(std::ceil((layout_.hall_y + 2 * margin) / resolution));
  grid.info.origin.position = {-margin, -margin, 0.0};
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(static_cast<std::size_t>(grid.info.width) * grid.info.height, -1);
  for (std::uint32_t j = 0; j < grid.info.height; ++j) {
    for (std::uint32_t i = 0; i < grid.info.width; ++i) {
      const double x = -margin + (i + 0.5) * resolution, y = -margin + (j + 0.5) * resolution;
      // 지도는 물체 없이 고정 구조물(미로 벽·기둥·수거함)만 담는다 (장면마다 바뀌는 박스는 뺀다).
      // 벽(두께 1~2 cm)이 셀(5 cm)보다 얇아서 셀 중심 한 점만 보면 가로 벽이 통째로 빠진다 → 셀과 겹치면 점유로 칠한다.
      bool occupied = false;
      const double reach = resolution / 2 - 1e-6;
      for (const auto& r : fixed_) occupied = occupied || (x >= r.min_x - reach && x <= r.max_x + reach && y >= r.min_y - reach && y <= r.max_y + reach);
      const bool inside = x > 0 && y > 0 && x < layout_.hall_x && y < layout_.hall_y;
      grid.data[static_cast<std::size_t>(j) * grid.info.width + i] = occupied ? 100 : inside ? 0 : -1;
    }
  }
  return grid;
}

void RecyclingFacilityWorld::make_opaque(std::vector<srf_simulator::render::Instance>& out, std::size_t from) {
  // 3D truth 뷰: 유리·비닐 같은 투명 재질도 불투명하게 그려 뒤가 비쳐 보이지 않게 한다.
  for (std::size_t i = from; i < out.size(); ++i) {
    auto& instance = out[i];
    if (instance.material.see_through) continue;  // 투명 PET 병은 비친다
    if (instance.material.blend == srf_simulator::render::Blend::Multiply) continue;  // 접촉 그림자 판은 그림자로 (불투명으로 바꾸면 흰 판이 된다)
    instance.material.blend = srf_simulator::render::Blend::Opaque;
    instance.material.opacity = 1.0F;
  }
}

void RecyclingFacilityWorld::add_render_instances(std::vector<srf_simulator::render::Instance>& out, bool opaque) const {
  const std::size_t from = out.size();
  out.insert(out.end(), static_instances_.begin(), static_instances_.end());
  add_obstacle_instances(out);
  if (opaque) make_opaque(out, from);
}

}  // namespace srf_recycling_ws::sim
