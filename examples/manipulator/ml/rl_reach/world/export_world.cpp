// 배울 세상을 시뮬레이터에서 그대로 꺼낸다 (창 · 카메라 없이): export_world <configs/app.yaml> <낼 폴더>  →  world.xml (빈 작업대 + 팔) · qpos0.txt
#include <mujoco/mujoco.h>

#include <cstdio>
#include <exception>
#include <filesystem>
#include <memory>
#include <string>

#include "srf_engine/app_config.hpp"
#include "srf_simulator/config/world_config.hpp"
#include "srf_simulator/physics.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/world.hpp"

int main(int argc, char** argv) {
  if (argc != 3) return std::fprintf(stderr, "쓰는 법: export_world <configs/app.yaml> <낼 폴더>\n"), 2;
  try {
    const std::string out = argv[2];
    const auto config = srf_engine::AppConfig::load(argv[1]);
    srf_simulator::World world(srf_simulator::WorldConfig::load((std::filesystem::path(argv[1]).parent_path() / "simulator/worlds/bench.yaml").string(), srf_simulator::with_simulator_package(config.paths())), srf_simulator::robots::make_robot);
    for (int i = 0; i < 200; ++i) world.step(0.01);
    auto& physics = *world.physics();
    char error[1000] = "";
    if (mj_saveXML(physics.spec(), (out + "/world.xml").c_str(), error, sizeof error) != 0) return std::fprintf(stderr, "mj_saveXML: %s\n", error), 1;
    std::FILE* f = std::fopen((out + "/qpos0.txt").c_str(), "w");
    if (f == nullptr) return std::fprintf(stderr, "쓸 수 없다: %s\n", out.c_str()), 1;
    for (int i = 0; i < physics.model()->nq; ++i) std::fprintf(f, "%.9g\n", physics.data()->qpos[i]);
    std::fclose(f);
    return 0;
  } catch (const std::exception& error) {
    return std::fprintf(stderr, "%s\n", error.what()), 1;
  }
}
