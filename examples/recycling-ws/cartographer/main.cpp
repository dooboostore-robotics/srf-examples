// cartographer (PC 전용): 로봇에 PeerNetwork 로 붙어 cartographer 노드 하나만 이 PC 에서 돌린다 (사용자 2026-12-18 — Pi 4 CPU 가 꽉 찼다).
//   로봇은 SRF_RECYCLING_WS_SLAM_REMOTE=1 로 켠다 (엔진이 cartographer 를 안 만든다). 이름이 같아 (cartographer_node) 로봇의 map_catalog ·
//   costmap · navigation 이 그대로 쓴다: 카메라 구름 · TF 를 받고 map → odom TF · map · map_surface 를 로봇으로 낸다.
//   파라미터는 엔진과 같은 것 (engine/cartographer_parameters.hpp).
//   srf_recycling_ws_cartographer [--server HOST:PORT] [--secret-key-file FILE] [--server-public-key KEY] [--slam]
#include <cstdlib>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "cartographer_parameters.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_engine/net/keys.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/env.hpp"

#ifndef SRF_RECYCLING_WS_URDF_PATH
#define SRF_RECYCLING_WS_URDF_PATH "configs/robots/srf_recycling_ws_description/urdf/turtlebot3_manipulation.urdf"
#endif

namespace {
std::atomic<bool> g_stop{false};
void request_stop(int signal) {
  if (g_stop.exchange(true) && signal == SIGINT) std::_Exit(130);  // 두 번째 Ctrl+C: 끝나기를 기다리지 않는다
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help()) {
    std::cout << "usage: srf_recycling_ws_cartographer [--server HOST:PORT] [--secret-key-file FILE] [--server-public-key KEY] [--slam] [--config APP_YAML]\n"
                 "  cartographer (SLAM · 위치 잡기) 를 로봇 밖 PC 에서 돌린다. 로봇은 SRF_RECYCLING_WS_SLAM_REMOTE=1 로 켠다\n"
                 "  --server 붙을 App (예: pak.local:9000). 안 주면 환경 변수 SRF_SERVER, 그것도 없으면 127.0.0.1:9000\n"
                 "  --slam   mapping 으로 시작 (없으면 idle — viz 의 start SLAM · load 로 바꾼다)\n"
                 "  --config App 설정 (app.yaml) — packages: 자기 몸 거르기의 package:// 메시. 없으면 메시를 못 찾는다\n"
                 "  센서: SRF_RECYCLING_WS_SLAM_SENSORS=camera (기본) | lidar+camera · 영상 움직임: SRF_RECYCLING_WS_VISUAL_TOPIC (기본 켬, off = 끔)\n";
    return 0;
  }
  const std::string robot = args.get("--server", srf_engine::env::get("SRF_SERVER", "127.0.0.1:9000"));
  const std::string secret_key = srf_engine::net::secret_key_argument(args), server_public_key = args.get("--server-public-key", "");  // 로봇이 목록의 App 만 받을 때
  const bool slam = args.flag("--slam");
  const std::string config = args.get("--config", std::string());
  for (const auto& list : {args.unknown(), args.positional()}) {
    if (!list.empty()) {
      std::cerr << "알 수 없는 인자: " << list.front() << " (--help)\n";
      return 2;
    }
  }
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);

  const bool lidar = srf_engine::env::get("SRF_RECYCLING_WS_SLAM_SENSORS", "camera") == "lidar+camera";
  const std::string points = srf_engine::env::get("SRF_RECYCLING_WS_POINTS_TOPIC", "camera/depth/color/points");
  // PC 는 CPU 가 넉넉하다: 영상 움직임 (Pi 에서 꺼야 했던 것) 은 기본으로 켠다
  const std::string visual = srf_engine::env::get("SRF_RECYCLING_WS_VISUAL_TOPIC", points);
  srf_engine::net::PeerNetworkOptions network;
  network.name = "srf_recycling_ws_cartographer";
  network.servers.emplace_back(robot, server_public_key);  // 끊기면 1 초마다 다시 붙는다
  network.secret_key = secret_key;
  srf_engine::Context::Options options;
  options.network = std::move(network);
  const auto app_config = config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(config);
  options.packages = app_config.packages();             // package:// 메시 (자기 몸 거르기)
  app_config.add_tool_network(options.network, false);  // network 절: 보안 · 열쇠 (명령줄이 이긴다). 붙기만 한다: 열쇠를 하나도 안 주면 보안 끔
  srf_cartographer::CartographerNode* node = nullptr;
  srf_engine::App app(
      [&](srf_engine::Context& context) {
        std::vector<std::unique_ptr<srf_engine::Node>> nodes;
        auto made = std::make_unique<srf_cartographer::CartographerNode>(
            context, "cartographer_node",
            srf_recycling_ws::cartographer_parameters(
                {.mode = slam ? "mapping" : "idle", .lidar = lidar, .scan_topic = "scan", .points_topic = points, .visual_topic = visual,
                 .map_surface = true}));
        node = made.get();
        nodes.push_back(std::move(made));
        return nodes;
      },
      options);
  std::printf("[cartographer] 로봇 %s 에 붙는다 (센서 %s · 영상 움직임 %s). Ctrl+C 로 끝난다.\n", robot.c_str(), lidar ? "lidar+camera" : "camera",
              visual == "off" ? "끔" : "켬");
  std::fflush(stdout);
  for (int tick = 0; !g_stop.load(); ++tick) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    if (tick % 25 != 0) continue;  // 5 s 마다 엔진과 같은 상태 줄
    const auto m = node->map_to_odom();
    std::printf("[cartographer] slam: mode=%s scans=%zu rejected=%zu localized=%s cells=%zu map_odom=%.3f,%.3f,%.1fdeg loops=%zu\n", node->mode().c_str(),
                node->scans(), node->rejected(), node->localized() ? "yes" : "no", node->map_cells(), m[0], m[1], m[2] * 180.0 / 3.141592653589793,
                node->loop_closures());
    std::fflush(stdout);
  }
  app.shutdown();
  return 0;
}
