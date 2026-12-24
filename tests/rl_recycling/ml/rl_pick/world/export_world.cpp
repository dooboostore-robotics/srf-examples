// 배울 세상을 지금 시뮬레이터에서 그대로 꺼낸다 (창 · 카메라 없이).
//   export_world <낼 폴더>  →  world.xml (시설 + 로봇 + 물건 여러 모양, 상자 없음) · qpos0.txt · items.txt
//   items: 한 줄에 하나 = 몸 이름 · 모양 · 종류 · 높이 · 굵기 · 누운 두께 둘 (0 이면 원기둥)
//   물건은 단단하다 (연성은 GPU 물리에 없다). 물건 몸은 gravcomp 1 로 떠 있고, 학습이 쓸 것 하나만 0 으로 바꿔 놓는다.
#include <QGuiApplication>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <string>

#include "robot/waffle_pi_arm.hpp"
#include "world/recycling_world.hpp"

using namespace srf_recycling_ws::sim;

int main(int argc, char** argv) {
  if (argc != 2) return std::fprintf(stderr, "쓰는 법: export_world <낼 폴더>\n"), 2;
  setenv("SRF_RECYCLING_WS_SOFT_ITEMS", "0", 1);
  qputenv("QT_QPA_PLATFORM", "offscreen");
  QGuiApplication app(argc, argv);
  const std::string out = argv[1], description = SRF_RECYCLING_WS_DESCRIPTION;
  SceneConfig scene;
  scene.items = 0, scene.obstacles = 0, scene.lying_ratio = 0.0;
  RecyclingWorld world;
  world.randomize(scene);
  auto* robot = static_cast<WafflePiArm*>(world.add(std::make_unique<WafflePiArm>(false, 1, description + "/urdf/turtlebot3_manipulation.urdf", description + "/srdf/turtlebot3_manipulation.srdf"), world.layout().robot_start));
  robot->set_manual_arm(false);
  robot->set_arm_command({-0.0001, -0.7636, -0.0893, 1.3569, 0.0175});  // 주행 자세, 손 열림
  for (int i = 0; i < 400; ++i) world.step(0.01);

  std::set<std::string> have;  // 종류마다 성한 것 · 찌그러진 것
  std::FILE* f = std::fopen((out + "/items.txt").c_str(), "w");
  if (f == nullptr) return std::fprintf(stderr, "쓸 수 없다: %s\n", out.c_str()), 1;
  for (int tries = 0; tries < 200 && have.size() < 6; ++tries) {
    const auto category = std::array{Category::Can, Category::Pet, Category::Paper}[static_cast<std::size_t>(tries % 3)];
    const int id = world.add_item(category, 5.0 + static_cast<double>(have.size()), 5.0);
    if (id == 0) return std::fprintf(stderr, "물건을 못 놓았다\n"), 1;
    for (const auto* item : world.items()) {
      if (item->id != id) continue;
      const std::string shape = std::string(category_name(category)) + (item->variant.find("crushed") != std::string::npos ? "_crushed" : "");
      if (!have.insert(shape).second) {
        world.remove_item(id);
        break;
      }
      mjs_findBody(world.physics()->spec(), item->body.c_str())->gravcomp = 1.0;
      std::fprintf(f, "%s %s %s %.5f %.5f %.5f %.5f\n", item->body.c_str(), shape.c_str(), category_name(category), item->length, item->diameter, item->lay_thin, item->lay_wide);
      break;
    }
  }
  std::fclose(f);
  if (have.size() != 6) return std::fprintf(stderr, "물건 모양이 %zu 가지뿐이다\n", have.size()), 1;
  auto& physics = *world.physics();
  physics.changed();
  std::string why;
  if (!physics.compile(why)) return std::fprintf(stderr, "컴파일: %s\n", why.c_str()), 1;
  char error[1000] = "";
  if (mj_saveXML(physics.spec(), (out + "/world.xml").c_str(), error, sizeof error) != 0) return std::fprintf(stderr, "mj_saveXML: %s\n", error), 1;
  f = std::fopen((out + "/qpos0.txt").c_str(), "w");
  if (f == nullptr) return std::fprintf(stderr, "쓸 수 없다: %s\n", out.c_str()), 1;
  for (int i = 0; i < physics.model()->nq; ++i) std::fprintf(f, "%.9g\n", physics.data()->qpos[i]);
  std::fclose(f);
  return 0;
}
