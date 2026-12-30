// 배울 세상을 벨트 시뮬레이터에서 그대로 꺼낸다: 첫 로봇의 왼팔 하나 · 벨트 · 물건 자리 둘 (원기둥 · 상자, 크기와 무게는 배우는 쪽이 세상마다 바꾼다)
//   export_pick_world --config app.yaml --world world.yaml --out <폴더>  →  world.xml · qpos0.txt · items.txt
#include <QGuiApplication>
#include <QTemporaryDir>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "srf_engine/app_config.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/world.hpp"
#include "dice.hpp"
#include "items/item_shop.hpp"
#include "srf_engine/util/yaml.hpp"
#include "world/line_world.hpp"

namespace {

using srf_simulator::Physics;

// 이름에 part 가 든 모터 · 짝 · 제외를 먼저, 그다음 몸을 지운다: 남으면 없는 관절을 가리킨다
void remove_arm(mjSpec* spec, const std::string& part, const std::string& root) {
  auto* body = mjs_findBody(spec, root.c_str());  // 지우기 전에: 지운 뒤에는 이름으로 못 찾는다
  if (body == nullptr) {
    std::string names;
    for (auto* e = mjs_firstElement(spec, mjOBJ_BODY); e != nullptr; e = mjs_nextElement(spec, e)) names += std::string(" ") + mjs_getString(mjs_asBody(e)->name);
    throw std::runtime_error("the world has no body named " + root + ", only" + names);
  }
  for (const auto type : {mjOBJ_ACTUATOR, mjOBJ_PAIR, mjOBJ_EXCLUDE}) {
    std::vector<mjsElement*> gone;
    for (auto* e = mjs_firstElement(spec, type); e != nullptr; e = mjs_nextElement(spec, e)) {
      std::string text;
      if (const auto* a = mjs_asActuator(e)) text = mjs_getString(a->target);
      if (const auto* p = mjs_asPair(e)) text = std::string(mjs_getString(p->geomname1)) + mjs_getString(p->geomname2);
      if (const auto* x = mjs_asExclude(e)) text = std::string(mjs_getString(x->bodyname1)) + mjs_getString(x->bodyname2);
      if (text.find(part) != std::string::npos) gone.push_back(e);
    }
    for (auto* e : gone) mjs_delete(e);
  }
  mjs_detachBody(spec, body);
}

// 떠 있는 자유로운 물건 하나. 벨트 줄의 물건과 같은 값 (마찰 · 손가락의 단단함) 으로
void add_item(Physics& physics, const char* name, mjtGeom shape, double grip_stiffness) {
  auto* body = mjs_addBody(physics.world_body(), nullptr);
  mjs_setString(body->name, name);
  body->pos[0] = -3.0, body->pos[1] = shape == mjGEOM_BOX ? 1.0 : 2.0, body->pos[2] = 1.0;
  body->gravcomp = 1.0;
  mjs_setString(mjs_addFreeJoint(body)->name, name);
  auto* geom = mjs_addGeom(body, nullptr);
  mjs_setString(geom->name, name);
  geom->type = shape;
  geom->size[0] = 0.0265, geom->size[1] = shape == mjGEOM_BOX ? 0.0265 : 0.06, geom->size[2] = 0.06;
  geom->mass = 0.015;
  geom->contype = srf_simulator::kEnvironmentContype, geom->conaffinity = srf_simulator::kEnvironmentConaffinity;
  geom->group = srf_simulator::kEnvironmentGroup;
  srf_simulator::ObjectPhysics values;
  values.grip_stiffness = grip_stiffness;
  physics.set_object_physics(geom, values);
}

// 벨트 줄에 나오는 물건 count 개의 크기와 무게: 한 줄에 종류 · 이름 · 모양 (round | box) · 반폭 셋 · 무게
void write_items(const srf_engine::Json& line, const srf_simulator::Paths& paths, const std::filesystem::path& file, int count) {
  const QTemporaryDir prints;
  const auto from = srf_engine::yaml::resolve_path(line["items"].as_string(), {}, paths);
  auto items = srf_engine::yaml::load(from);
  std::vector<std::string> kinds;
  for (const auto& [kind, values] : items["kinds"].as_object()) kinds.push_back(kind);
  const auto& shares = line["feed"]["shares"];
  for (const auto& kind : kinds) items["kinds"][kind]["share"] = shares.contains(kind) ? shares[kind] : srf_engine::Json(0.0);
  const openarm_recycling::ItemShop shop(items, from, paths, prints.path().toStdString());
  openarm_recycling::Dice dice(1000);
  std::ofstream out(file);
  for (int i = 0; i < count; ++i) {
    const auto item = shop.make(dice);
    bool round = false;
    double x = 0.0, y = 0.0, low = 1.0, high = 0.0;
    for (const auto& [name, part] : item.config.parts) {
      if (!part.collides) continue;
      const bool cylinder = part.shape == srf_simulator::SolidShape::Cylinder;
      round = round || cylinder;
      x = std::max(x, part.a), y = std::max(y, cylinder ? part.a : part.b), low = std::min(low, part.z0), high = std::max(high, part.z0 + part.height);
    }
    out << item.kind << ' ' << item.variant << ' ' << (round ? "round" : "box") << ' ' << x << ' ' << y << ' ' << (high - low) / 2 << ' ' << item.config.physics.mass.value_or(0.0) << "\n";
  }
  if (!out) throw std::runtime_error("cannot write " + file.string());
}

int run(const srf_engine::Args& args) {
  const auto config = srf_engine::AppConfig::load(std::filesystem::absolute(args.get("--config")).string());
  const std::filesystem::path out = args.get("--out");
  const auto line = config.config("line").value();
  openarm_recycling::LineWorld settings(args.get("--world"), "", srf_simulator::with_simulator_package(config.paths()));
  if (!args.unknown().empty()) throw std::runtime_error("unknown argument: " + args.unknown().front());
  settings.raise_robots(line["raise"].as_double()), settings.widen_belt(line["wide"].as_double());
  auto one = settings.config();
  one.robots.resize(1);
  std::erase_if(one.objects, [](const auto& object) { return object.name != "floor" && object.name != "line" && object.name != "stand_1"; });
  srf_simulator::World world(one, srf_simulator::robots::make_robot);
  world.step(0.01);
  auto& physics = *world.physics();
  remove_arm(physics.spec(), "right_", "robot/openarm_right_link0");
  physics.changed();
  for (const char* finger : {"robot/openarm_left_left_finger", "robot/openarm_left_right_finger"}) physics.add_grip_body(finger);
  const double stiffness = line["feed"]["grip_stiffness"].as_double();
  add_item(physics, "item_round", mjGEOM_CYLINDER, stiffness), add_item(physics, "item_box", mjGEOM_BOX, stiffness);
  physics.changed();
  std::string why;
  if (!physics.compile(why)) throw std::runtime_error("cannot compile the world: " + why);
  std::filesystem::create_directories(out);
  char error[1000] = "";
  if (mj_saveXML(physics.spec(), (out / "world.xml").c_str(), error, sizeof error) != 0) throw std::runtime_error(std::string("mj_saveXML: ") + error);
  write_items(line, srf_simulator::with_simulator_package(config.paths()), out / "items.txt", 3000);
  std::ofstream start(out / "qpos0.txt");
  start.precision(9);
  for (int i = 0; i < physics.model()->nq; ++i) start << physics.data()->qpos[i] << "\n";
  std::printf("%d joints, %d motors, %d shapes, %d pairs -> %s\n", physics.model()->njnt, physics.model()->nu, physics.model()->ngeom, physics.model()->npair, out.c_str());
  return start ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
  qputenv("QT_QPA_PLATFORM", "offscreen");
  QGuiApplication app(argc, argv);
  try {
    return run(srf_engine::Args(argc, argv));
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[export_pick_world] %s\n", error.what());
    return 1;
  }
}
