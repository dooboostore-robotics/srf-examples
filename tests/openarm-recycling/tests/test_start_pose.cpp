// 줄 전체에서: 팔이 무게에 처진 뒤에 줍기를 준비해도 시작한다
//   팔의 모델이 있어야 돈다: test_start_pose artifacts/app.yaml configs/worlds/line.yaml
#include <QGuiApplication>

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>

#include "belt_line.hpp"

using namespace openarm_recycling;

int main(int argc, char** argv) {
  if (argc != 3) return std::fprintf(stderr, "usage: test_start_pose artifacts/app.yaml configs/worlds/line.yaml\n"), 2;
  qputenv("QT_QPA_PLATFORM", "offscreen");
  const QGuiApplication application(argc, argv);  // 물건의 겉그림의 글꼴
  BeltLineOptions options;
  options.world_file = argv[2], options.port = 9802;
  BeltLine line(srf_engine::AppConfig::load(std::filesystem::absolute(argv[1]).string()), options);
  line.run(0.5);  // 진짜 팔은 늘 이만큼 처져 있다
  try {
    line.pick();
  } catch (const std::exception& error) {
    std::printf("failed: arms that sagged before the start do not pick: %s\n", error.what()), std::fflush(stdout);
    std::_Exit(1);
  }
  std::printf("ok: arms that sagged before the start pick\n");
}
