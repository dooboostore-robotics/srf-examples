// 시뮬레이터 app: 벨트 줄과 OpenArm 두 대. 로봇마다 진짜와 같은 노드가 제 App 에서 돈다
//   --seconds 를 주면 그만큼을 되는 대로 빠르게 돌고 끝난다 (--pictures 폴더: 끝에 그림을 쓴다). 안 주면 실시간으로, Ctrl-C 까지
#include <QGuiApplication>
#include <pthread.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "belt_line.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/util/args.hpp"
#include "stall_watch.hpp"
#include "view/line_camera.hpp"

namespace {

using namespace openarm_recycling;

int run(const srf_engine::Args& args, const sigset_t& stop) {
  const auto config = srf_engine::AppConfig::load(std::filesystem::absolute(args.get("--config")).string());  // packages 의 상대 경로가 다른 폴더의 파일에서도 맞게
  BeltLineOptions options;
  options.world_file = args.get("--world");
  options.layout = args.get("--layout");
  options.seed = args.get("--seed", options.seed);
  options.host = args.get("--bind", options.host);
  options.port = args.get("--port", options.port);
  options.detector = args.get("--detector");
  const double seconds = args.get("--seconds", 0.0);
  const std::string pictures = args.get("--pictures");
  const std::string film = args.get("--film");
  const double film_from = args.get("--film-from", 0.0), film_every = args.get("--film-every", 0.5);
  const bool pick = args.flag("--pick");
  const double speed = args.get("--speed", 1.0);
  if (!args.unknown().empty()) throw std::runtime_error("unknown argument: " + args.unknown().front());

  BeltLine line(config, options);
  if (pick) line.pick();
  line.set_speed(speed);
  if (seconds <= 0.0) {
    line.start();
    std::printf("[simulator] %zu robots from %s:%d on, belt running. Ctrl-C ends it\n", line.robots().size(), options.host.c_str(), options.port), std::fflush(stdout);
    int signal = 0;
    sigwait(&stop, &signal);
    line.stop();
  } else {
    const auto began = std::chrono::steady_clock::now();
    if (pick) {  // 제어기와 손은 제 스레드에서 돈다: 시계가 그 곁을 앞질러 가지 않게 실시간으로
      const auto now = [&] { return line.robots().front()->context().now(); };
      std::unique_ptr<LineCamera> camera;
      if (!film.empty()) std::filesystem::create_directories(pictures), camera = std::make_unique<LineCamera>(line);
      double next = film_from;
      line.start();
      const std::string stacks = (std::filesystem::temp_directory_path() / ("simulator_stall_" + std::to_string(getpid()) + ".txt")).string();
      const StallWatch watch(now, stacks, 20.0, [&] { std::fprintf(stderr, "[simulator] the simulation stands still at %.2f s: the stacks are in %s\n", now(), stacks.c_str()), std::fflush(nullptr), std::_Exit(3); });  // 멈춘 스레드는 기다려도 안 끝난다
      while (now() < seconds) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        if (!camera || now() < next) continue;
        line.set_speed(0.0), std::this_thread::sleep_for(std::chrono::milliseconds(30));  // 찍는 동안 세운다
        char name[32];
        std::snprintf(name, sizeof(name), "/film_%06.2f.png", now());
        camera->take(film, pictures + name);
        line.set_speed(speed), next += film_every;
      }
      line.stop();
    } else if (!film.empty()) {
      std::filesystem::create_directories(pictures);
      const LineCamera camera(line);
      for (int i = 1; i * film_every <= seconds; ++i) {
        line.run(film_every);
        if (i * film_every < film_from) continue;
        char name[32];
        std::snprintf(name, sizeof(name), "/film_%06.2f.png", i * film_every);
        camera.take(film, pictures + name);
      }
    } else {
      line.run(seconds);
    }
    std::printf("[simulator] %.0f s of the line in %.1f s\n", seconds, std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count());
  }
  std::fputs(line.report().c_str(), stdout);
  for (const auto& robot : line.robots()) if (const auto why = robot->device().stopped_by(); !why.empty()) std::printf("[simulator] %s stopped by itself: %s\n", robot->body().name.c_str(), why.c_str());
  for (const auto& robot : line.pickers()) {
    for (std::size_t i = 0; i < robot->arms(); ++i) {
      const auto& arm = robot->arm(i);
      for (const auto& [kind, n] : arm.counts()) std::printf("[simulator] %s, %s: tried %d, brought %d, empty hand %d, lost %d, stuck %d, gone %d\n", arm.name().c_str(), kind.c_str(), n.tried, n.brought, n.empty, n.lost, n.stuck, n.gone);
      std::printf("[simulator] %s: refused %d, stopped %d, borrowed the middle %d, kept a way %d, dropped it %d, at work %.0f s\n", arm.name().c_str(), arm.refused(), arm.stopped(), arm.borrowed(), arm.kept(), arm.dropped(), arm.worked());
    }
  }
  if (pictures.empty()) return 0;
  std::filesystem::create_directories(pictures);
  const LineCamera camera(line);
  for (const auto& view : camera.views()) camera.take(view, pictures + "/" + view + ".png");
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config") || !args.value("--world")) {
    std::fprintf(stderr, "usage: simulator --config artifacts/app.yaml --world configs/worlds/line.yaml [--layout NAME] [--seed 1] [--pick [--speed 1]] [--seconds 60 [--pictures DIR [--film VIEW] [--film-from 0] [--film-every 0.5]]] [--detector http://127.0.0.1:8771/detect/belt_v5] [--port 9000] [--bind 127.0.0.1]\n");
    return args.help() ? 0 : 2;
  }
  sigset_t stop;
  sigemptyset(&stop), sigaddset(&stop, SIGINT), sigaddset(&stop, SIGTERM);
  if (!args.value("--seconds")) pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // 스레드를 만들기 전에: sigwait 가 받는다. --seconds 는 기다리지 않으니 신호가 그대로 끝낸다
  if (!qEnvironmentVariableIsSet("QT_QPA_PLATFORM")) qputenv("QT_QPA_PLATFORM", "offscreen");  // 창을 열지 않는다
  const QGuiApplication app(argc, argv);
  try {
    return run(args, stop);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[simulator] %s\n", error.what());
    return 1;
  }
}
