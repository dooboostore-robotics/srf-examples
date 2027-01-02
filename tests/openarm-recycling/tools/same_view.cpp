// 시뮬레이터의 카메라와 data-make 의 카메라가 같은 순간을 같게 보나: 로봇의 카메라마다 둘이 그린 그림을 쓰고, 다른 화소가 있으면 1 로 끝난다
//   data-make 가 흔드는 것 (다는 자리의 오차 · 빛 · 몸의 색 · 번짐) 은 모두 0 으로 둔다
#include <QGuiApplication>
#include <QImage>

#include <cstdio>
#include <exception>
#include <filesystem>

#include "belt_line.hpp"
#include "camera/camera_rig.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/yaml.hpp"
#include "view/line_camera.hpp"

int main(int argc, char** argv) {
  using namespace openarm_recycling;
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config") || !args.value("--world") || !args.value("--pictures")) {
    std::fprintf(stderr, "usage: same_view --config artifacts/app.yaml --world configs/simulator/worlds/line.yaml --pictures DIR [--seconds 40] [--seed 1] [--port 9000]\n");
    return args.help() ? 0 : 2;
  }
  try {
    if (!qEnvironmentVariableIsSet("QT_QPA_PLATFORM")) qputenv("QT_QPA_PLATFORM", "offscreen");  // 창을 열지 않는다
    const QGuiApplication app(argc, argv);
    BeltLineOptions options;
    options.world_file = args.get("--world"), options.seed = args.get("--seed", options.seed), options.port = args.get("--port", options.port);
    BeltLine line(srf_engine::AppConfig::load(std::filesystem::absolute(args.get("--config")).string()), options);
    line.run(args.get("--seconds", 40.0));
    const std::string folder = args.get("--pictures");
    std::filesystem::create_directories(folder);

    std::map<std::string, Item> items;
    for (const auto& one : line.items()) items.emplace(one.name, one.item);
    const data_make::BeltScene scene(line.world(), items, 0.0);
    const auto& body = line.settings().robots.front().object;
    const RobotFigure figure(body.urdf, body.packages);
    std::vector<srf_simulator::render::Instance> robots;
    for (const auto& robot : line.robots()) figure.add_instances(robot->base(), robot->body().joint_positions(), robots);
    for (auto& part : robots) part.id = data_make::kRobot;
    const auto still = srf_engine::yaml::parse("{tilt_deg: [0, 0], exposure: [0, 0], cover: 1, pose_error: {m: 0, deg: 0}}");
    auto cameras = srf_engine::Json::object();
    for (const auto& [name, values] : line.values()["cameras"].as_object()) cameras[name] = still;
    const data_make::CameraRig rig(cameras, line.values(), srf_engine::yaml::parse("{key: [0, 0], ambient: [1, 1], dim: [0, 0], warm: [0, 0], background: [0, 0]}"));
    const LineCamera simulator(line);
    Dice dice(1);
    int wrong = 0;
    for (const auto& robot : line.robots()) {
      for (const auto& [name, values] : cameras.as_object()) {
        const std::string view = robot->body().name + "_" + name, mine = folder + "/" + view + "_simulator.png";
        simulator.take(view, mine);
        auto shot = rig.aim(name, figure, robot->base(), robot->body().joint_positions(), 0.0, dice);
        shot.light = simulator.light();
        const auto picture = rig.take(shot, scene, robots);
        const QImage theirs(picture.rgb.data(), picture.width, picture.height, picture.width * 3, QImage::Format_RGB888);
        theirs.save(QString::fromStdString(folder + "/" + view + "_data_make.png"));
        const QImage drawn = QImage(QString::fromStdString(mine)).convertToFormat(QImage::Format_RGB888);
        int different = 0;
        for (int y = 0; y < theirs.height(); ++y) for (int x = 0; x < theirs.width(); ++x) different += theirs.pixel(x, y) != drawn.pixel(x, y) ? 1 : 0;
        wrong += different;
        std::printf("%s: %d of %d pixels differ, %zu items in view\n", view.c_str(), different, theirs.width() * theirs.height(), picture.seen.size());
      }
    }
    return wrong == 0 ? 0 : 1;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[same_view] %s\n", error.what());
    return 1;
  }
}
