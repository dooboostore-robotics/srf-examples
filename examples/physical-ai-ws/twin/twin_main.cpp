// 복제 (twin): 진짜 로봇 · 진짜 역할의 App 에 붙어 받기만 하면서 같은 명령으로 움직인다. 차이를 창에 숫자로 적는다 (맞추기 전 · 후)
//   physical_ai_twin --found FILE.yaml [--server HOST:PORT]
#include <QApplication>
#include <QComboBox>
#include <QDockWidget>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <pthread.h>
#include <signal.h>

#include <chrono>
#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <thread>

#include "scene.hpp"
#include "sim_robot.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_simulator/scene/scene_view.hpp"
#include "srf_twin/mirror/live.hpp"
#include "srf_twin/mirror/window.hpp"

using namespace physical_ai;

namespace {
QString table(const srf_twin::LiveState& s) {
  const auto row = [](const char* name, const srf_twin::Difference& d, const char* color) {
    return QString("<tr><td style='color:%1'><b>%2</b></td><td>%3 °</td><td>%4 mm</td><td>%5 °</td><td>%6 mm</td><td>%7 °</td></tr>")
        .arg(color, name)
        .arg(d.joint / sim::kDeg, 0, 'f', 2)
        .arg(d.tip * 1e3, 0, 'f', 1)
        .arg(d.wheel / sim::kDeg, 0, 'f', 1)
        .arg(d.body * 1e3, 0, 'f', 0)
        .arg(d.yaw / sim::kDeg, 0, 'f', 1);
  };
  QString out = "<b>진짜와의 차이</b><table cellspacing=0 cellpadding=5><tr><td></td><td>관절</td><td>손끝</td><td>바퀴</td><td>몸 자리</td><td>몸 방향</td></tr>";
  if (s.running) out += row("맞추기 전", s.before, "#e07a5f") + row("맞춘 뒤", s.after, "#4aa96c");
  return out + "</table><small>관절 · 손끝 = 최근 10 초 (RMS · 중앙값), 바퀴 · 몸 = 시작한 뒤로 쌓인 것 (몸은 라이다로 잰다)<br>" + QString::fromStdString(s.status) + QString(" · 뒤처짐 %1 s").arg(s.behind, 0, 'f', 2) + "</small>";
}

void print(const srf_twin::LiveState& s) {
  std::printf("[twin] %.1f s %s", s.time, s.status.c_str());
  if (s.running)
    for (const auto& [name, d] : {std::pair{"전", s.before}, std::pair{"후", s.after}})
      std::printf(" | %s 관절 %.3f° 손끝 %.2f mm 바퀴 %.2f° 몸 %.1f mm %.2f°", name, d.joint / sim::kDeg, d.tip * 1e3, d.wheel / sim::kDeg, d.body * 1e3, d.yaw / sim::kDeg);
  std::printf(" | 뒤처짐 %.2f s\n", s.behind);
  std::fflush(stdout);
}

int run(int argc, char** argv) {
  const srf_engine::Args args(argc, argv, {"--headless", "--no-camera"});
  const std::string found = args.get("--found", ""), robot = args.get("--server", "127.0.0.1:9310"), scene_name = args.get("--scene", "approach"), config = args.get("--config", ""),
                    place = args.get("--place", ""), screenshot = args.get("--screenshot", ""), shown = args.get("--show", "after"), bind = args.get("--bind", "127.0.0.1");
  const std::string server_key = args.get("--server-key", "");
  const bool headless = args.flag("--headless"), camera = !args.flag("--no-camera");
  const double duration = args.get("--duration", 0.0);
  const int port = args.get("--port", 9311);
  if (args.help() || found.empty() || (shown != "after" && shown != "before" && shown != "mirror") || !args.unknown().empty()) {
    std::fprintf(stderr, "usage: physical_ai_twin --found FILE.yaml [--server 127.0.0.1:9310] [--server-key KEY] [--config app.yaml] [--port 9311] [--bind ADDRESS]\n"
                         "         [--scene approach|curve] [--show after|before|mirror] [--place left|right] [--no-camera] [--headless] [--duration SEC] [--screenshot PATH]\n"
                         "  진짜가 서 있을 때 켠다 (첫 1 초의 스캔이 몸 자리의 기준). --scene 은 진짜가 선 판과 같게\n"
                         "  --server: 붙을 App, 곧 진짜 로봇 (예: --server pak.local:9000). 안 주면 127.0.0.1:9310\n"
                         "  --server-key: 진짜 로봇의 공개키 (srf-key:…), 그 로봇에 목록 (network.clients) 이 있을 때. 내 비밀키는 --config 의 network.key_file\n"
                         "  --bind: 기본 127.0.0.1 (이 PC 만). 다른 기기에 열려면 0.0.0.0. app.yaml 에 network.security: true 가 없으면 누구나 붙는다 (있으면 network.clients 의 App 만)\n");
    return args.help() ? 0 : 2;
  }
  twin::TwinOptions options{.robot = srf_engine::net::PeerServer(robot, server_key), .found = sim::RobotPhysics::load(found), .scene = twin::scene(scene_name), .config = {}, .camera = camera, .port = port};
  if (!config.empty()) options.config = RobotConfig::load(config);
  options.config.open_to(bind);

  sigset_t stop;
  sigemptyset(&stop), sigaddset(&stop, SIGINT), sigaddset(&stop, SIGTERM);
  if (headless) pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // 스레드를 만들기 전에
  srf_simulator::SharedScene scene;
  srf_simulator::SnapshotStore snapshots;
  std::unique_ptr<QApplication> application;
  if (!headless) {
    if (!screenshot.empty()) qputenv("SRF_SIM_VIEW", "cpu");  // 시뮬레이터 (simulator/main.cpp) 와 같다: 그림으로 저장할 때는 CPU 렌더러
    application = std::make_unique<QApplication>(argc, argv);
  }
  srf_twin::LiveTwin live(twin::live_options(options));
  live.show(shown == "mirror" ? srf_twin::Shown::Mirror : shown == "before" ? srf_twin::Shown::Before : srf_twin::Shown::After);
  if (headless) {
    live.start();
    const auto began = std::chrono::steady_clock::now();
    const timespec wait{2, 0};
    while (sigtimedwait(&stop, nullptr, &wait) < 0) {
      print(live.state());
      if (duration > 0.0 && std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count() >= duration) break;
    }
    return 0;
  }
  live.draw = [&](std::vector<srf_simulator::render::Instance> instances, std::shared_ptr<const srf_simulator::SimulatorSnapshot> snapshot) {
    if (snapshot) snapshots.set(std::move(snapshot));
    std::lock_guard<std::mutex> lock(scene.mutex);
    scene.instances = std::move(instances);
  };
  srf_engine::Context keys;  // 이 창의 키보드는 아무 로봇에도 가지 않는다 (진짜는 진짜 창에서 몬다)
  srf_engine::Node node(keys, "twin_ui");
  srf_simulator::SceneWindow window(scene, snapshots, node, "cmd_vel_teleop");
  window.setWindowTitle("복제 (twin) — 진짜와 같은 명령");
  window.setAttribute(Qt::WA_ShowWithoutActivating);
  auto* dock = new QDockWidget("진짜와의 차이", &window);
  auto* body = new QWidget(dock);
  auto* column = new QVBoxLayout(body);
  auto* text = new QLabel(body);
  text->setWordWrap(true);
  auto* choice = new QComboBox(body);
  choice->addItems({"보이는 것: 맞춘 복제 (같은 명령)", "보이는 것: 안 맞춘 복제 (같은 명령)", "보이는 것: 거울 (진짜에서 잰 값 그대로)"});
  choice->setCurrentIndex(shown == "mirror" ? 2 : shown == "before" ? 1 : 0);
  auto* again = new QPushButton("진짜의 지금 자리에서 다시 시작", body);
  column->addWidget(text), column->addWidget(choice), column->addWidget(again);
  dock->setWidget(body);
  window.addDockWidget(Qt::BottomDockWidgetArea, dock);
  QObject::connect(choice, &QComboBox::currentIndexChanged, &window, [&live](int i) { live.show(static_cast<srf_twin::Shown>(i)); });
  QObject::connect(again, &QPushButton::clicked, &window, [&live] { live.restart(); });
  QTimer refresh;
  QObject::connect(&refresh, &QTimer::timeout, &window, [&] { text->setText(table(live.state())); });
  refresh.start(200);
  srf_twin::place_window(window, place);
  live.start();
  window.show();
  if (duration > 0.0)
    QTimer::singleShot(static_cast<int>(duration * 1000), &window, [&] {
      print(live.state());
      if (!screenshot.empty()) window.grab().save(QString::fromStdString(screenshot));
      QApplication::quit();
    });
  application->exec();
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[twin] %s\n", error.what());
    return 1;
  }
}
