// 손이 닿는 곳: 로봇 · 팔마다 벨트 위의 격자를 보고, 숫자로 찍고 벨트 위에 색으로 그린다 (초록 = 어떻게 누워 있어도, 노랑 = 몇 쪽으로만, 빨강 = 못 잡는다)
#include <QGuiApplication>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <map>

#include "belt_line.hpp"
#include "engine/planning/reach_map.hpp"
#include "obstacle_map.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/util/args.hpp"
#include "view/line_camera.hpp"

int main(int argc, char** argv) {
  using namespace openarm_recycling;
  namespace render = srf_simulator::render;
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config") || !args.value("--world")) {
    std::fprintf(stderr, "usage: reach --config artifacts/app.yaml --world configs/simulator/worlds/line.yaml [--layout NAME] [--seconds 42] [--pictures DIR] [--port 9000]\n");
    return args.help() ? 0 : 2;
  }
  try {
    if (!qEnvironmentVariableIsSet("QT_QPA_PLATFORM")) qputenv("QT_QPA_PLATFORM", "offscreen");  // 창을 열지 않는다
    const QGuiApplication app(argc, argv);
    const auto config = srf_engine::AppConfig::load(std::filesystem::absolute(args.get("--config")).string());
    const auto arms = openarm_srf::ArmsConfig::load(config);
    BeltLineOptions options;
    options.world_file = args.get("--world"), options.layout = args.get("--layout"), options.port = args.get("--port", options.port);
    BeltLine line(config, options);
    line.run(args.get("--seconds", 42.0));
    const double speed = line.belt().speed, top = line.belt().top;

    std::vector<render::Instance> tiles;
    for (const auto& robot : line.robots()) {
      const auto& at = robot->body().pose;
      const srf_engine::msgs::Transform stands{{at.x, at.y, robot->body().z}, srf_engine::math::from_yaw(at.theta)};
      const auto map = obstacle_map(line.world(), at);
      std::map<std::pair<double, double>, int> best;
      for (const char* side : {"left", "right"}) {
        const ArmModel arm(arms, side, stands);
        const auto now = robot->body().joint_positions();
        const auto tip = arm.tip(arm.of(now)).translation;
        std::printf("%s %s: the hand waits at %.3f %.3f %.3f\n", robot->body().name.c_str(), side, tip.x, tip.y, tip.z);
        ReachOptions grid;
        grid.x = {at.x - 0.6, at.x + 0.6}, grid.y = {-0.16, 0.16}, grid.z = top + 0.03;
        const ReachMap reach(arm, line.check(), map, now, grid);
        std::map<double, std::array<double, 2>> span;  // y → 한쪽이라도 · 어느 쪽이든 잡는 x 의 길이
        for (const auto& cell : reach.cells()) {
          span[cell.y][0] += cell.closings > 0 ? grid.step : 0.0, span[cell.y][1] += cell.closings == ReachMap::kClosings ? grid.step : 0.0;
          auto& one = best[{cell.x, cell.y}];
          one = std::max(one, cell.closings);
        }
        for (const auto& [y, length] : span) std::printf("  y %+.2f: some way %.2f m (%.1f s), any way %.2f m (%.1f s)\n", y, length[0], length[0] / speed, length[1], length[1] / speed);
      }
      for (const auto& [where, closings] : best) {
        const render::Color color = closings == 0 ? render::Color{0.75F, 0.1F, 0.08F} : closings == ReachMap::kClosings ? render::Color{0.1F, 0.6F, 0.15F} : render::Color{0.9F, 0.7F, 0.1F};
        tiles.push_back({render::make_box(0.036, 0.036, 0.002), render::Pose::translation(where.first, where.second, top + 0.003), render::solid(color), -1, nullptr, {}});
      }
    }
    if (const std::string pictures = args.get("--pictures"); !pictures.empty()) {
      std::filesystem::create_directories(pictures);
      const LineCamera camera(line);
      for (const auto& view : camera.views()) camera.take(view, pictures + "/" + view + ".png", tiles);
    }
    std::fputs(line.report().c_str(), stdout);
    return 0;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[reach] %s\n", error.what());
    return 1;
  }
}
