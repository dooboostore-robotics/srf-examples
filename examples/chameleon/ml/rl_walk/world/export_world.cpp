// Takes the world to learn in out of the simulator as it is, without window and camera: export_world <configs/app.yaml> <ground.yaml> <folder>  →  world.xml (floor, boxes, pucks, bumps, the chameleon standing) and qpos0.txt
#include <mujoco/mujoco.h>

#include <cstdio>
#include <exception>
#include <memory>
#include <string>

#include "engine/walk/leg.hpp"
#include "simulator/chameleon_body.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/world.hpp"

namespace {
constexpr int kBoxes = 104;  // BOXES in env.py
constexpr int kRounds = 32;  // ROUNDS in env.py: the first half pucks, the others bumps

// Boxes, pucks (cylinders) and bumps (ellipsoids) under the floor. Where they come up, how long, wide and high each is, says env.py
void add_things(mjSpec* spec) {
  for (int i = 0; i < kBoxes + kRounds; ++i) {
    const int round = i - kBoxes;
    auto* body = mjs_addBody(mjs_findBody(spec, "world"), nullptr);
    mjs_setString(body->name, (round < 0 ? "box_" + std::to_string(i) : "round_" + std::to_string(round)).c_str());
    body->pos[2] = -2.0;
    auto* thing = mjs_addGeom(body, nullptr);
    thing->type = round < 0 ? mjGEOM_BOX : round < kRounds / 2 ? mjGEOM_CYLINDER : mjGEOM_ELLIPSOID;
    for (double& size : thing->size) size = 0.1;
    thing->friction[0] = 0.3;  // as the floor: MuJoCo takes the larger one, so the foot decides
    thing->rgba[0] = 0.75F, thing->rgba[1] = 0.55F, thing->rgba[2] = 0.15F;
  }
}

// The simulator stops a motor before its leg touches another leg or the plates (robots::Arm). Here the bodies themselves do it: what reaches furthest, the fore arm and the hand, touches the rest of the body
void let_legs_touch(mjSpec* spec) {
  for (const std::string leg : chameleon::kLegs)
    for (const char* link : {"_link4", "_link5"})
      for (auto* one = mjs_firstChild(mjs_findBody(spec, (leg + link).c_str()), mjOBJ_GEOM, false); one != nullptr; one = mjs_nextChild(mjs_findBody(spec, (leg + link).c_str()), one, false)) mjs_asGeom(one)->conaffinity = 1 | srf_simulator::kRobotContype;
}

// For the pictures: a lamp, and squares of 50 cm on the floor to see how far it gets
void draw_floor(mjSpec* spec) {
  auto* lamp = mjs_addLight(mjs_findBody(spec, "world"), nullptr);
  lamp->directional = 1, lamp->castshadow = 1;
  lamp->pos[2] = 5.0, lamp->dir[0] = 0.4, lamp->dir[1] = -0.5, lamp->dir[2] = -1.0;
  for (float& color : lamp->diffuse) color = 0.7F;
  for (float& color : lamp->ambient) color = 0.2F;
  auto* squares = mjs_addTexture(spec);
  mjs_setString(squares->name, "squares");
  squares->type = mjTEXTURE_2D, squares->builtin = mjBUILTIN_CHECKER, squares->width = squares->height = 300;
  for (int i = 0; i < 3; ++i) squares->rgb1[i] = 0.50, squares->rgb2[i] = 0.62;
  auto* material = mjs_addMaterial(spec, nullptr);
  mjs_setString(material->name, "squares");
  mjs_setInStringVec(material->textures, mjTEXROLE_RGB, "squares");
  material->texrepeat[0] = material->texrepeat[1] = 1.0F, material->texuniform = 1;
  mjs_setString(mjs_asGeom(mjs_findElement(spec, mjOBJ_GEOM, "floor"))->material, "squares");
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 4) return std::fprintf(stderr, "usage: export_world <configs/app.yaml> <ground.yaml> <folder>\n"), 2;
  try {
    const std::string out = argv[3];
    const auto config = srf_engine::AppConfig::load(argv[1]);
    srf_simulator::World world(srf_simulator::WorldConfig::load(argv[2], srf_simulator::with_simulator_package(config.paths())), [](const srf_simulator::RobotConfig& robot) { return std::make_unique<chameleon::ChameleonBody>(robot, false, 42U); });
    for (int i = 0; i < 200; ++i) world.step(0.01);
    auto& physics = *world.physics();
    char error[1000] = "";
    mjSpec* spec = mj_copySpec(physics.spec());
    spec->option.timestep = 0.005;  // sim_dt in env_cfg.py. As legged_gym: more than twice as fast as with the 2 ms of the simulator
    add_things(spec), let_legs_touch(spec), draw_floor(spec);
    if (mj_compile(spec, nullptr) == nullptr) return std::fprintf(stderr, "mj_compile: %s\n", mjs_getError(spec)), 1;
    if (mj_saveXML(spec, (out + "/world.xml").c_str(), error, sizeof error) != 0) return std::fprintf(stderr, "mj_saveXML: %s\n", error), 1;
    std::FILE* file = std::fopen((out + "/qpos0.txt").c_str(), "w");
    if (file == nullptr) return std::fprintf(stderr, "cannot write to %s\n", out.c_str()), 1;
    for (int i = 0; i < physics.model()->nq; ++i) std::fprintf(file, "%.9g\n", physics.data()->qpos[i]);
    std::fclose(file);
    return 0;
  } catch (const std::exception& error) {
    return std::fprintf(stderr, "%s\n", error.what()), 1;
  }
}
