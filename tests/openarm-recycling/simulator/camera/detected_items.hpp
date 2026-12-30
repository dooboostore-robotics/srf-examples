#pragma once
// 로봇의 가슴 카메라와 검출 서버 (object-detector-server) 가 본 물건만, 서버가 말한 종류로
//   upstream: 벨트의 앞쪽 로봇이 본 것 (SeenItems)
//   shortcut: 자리 · 크기 · 자세는 시뮬레이터의 것이다. 검출망이 잃는 몫만 잰다. 진짜 로봇에는 깊이에서 재는 것이 있어야 한다
#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "camera/link_camera.hpp"
#include "camera/seen_items.hpp"
#include "engine/picking/item_source.hpp"
#include "robot_station.hpp"
#include "view/robot_figure.hpp"

namespace openarm_recycling {

class DetectedItems : public ItemSource {
 public:
  struct Settings {
    std::string url;           // http://…/detect/<모델>
    double look = 0.0, grip = 0.0;  // 이보다 낮은 답은 버린다, 한 번은 이보다 높아야 집는다
    srf_simulator::render::Lighting light;
  };
  // 모두 이것보다 오래 산다
  DetectedItems(srf_simulator::Simulator& simulator, const std::vector<std::unique_ptr<RobotStation>>& robots, RobotStation& robot, const RobotFigure& figure, LinkCamera camera, const ItemSource& known, Settings settings, const DetectedItems* upstream);
  ~DetectedItems() override { stop(); }
  void start();
  void stop();
  [[nodiscard]] std::vector<BeltItem> items() const override;
  void tried(const std::string& name) override { seen_.tried(name); }
  [[nodiscard]] std::string report() const;  // 영어

 private:
  struct Scene {  // 한 순간
    std::vector<srf_simulator::render::Instance> instances;
    srf_simulator::render::Camera camera;
    std::vector<BeltItem> items;
  };
  static constexpr double kEvery = 0.2;   // s
  void run(const std::stop_token& stop);
  [[nodiscard]] Scene look();  // 시뮬레이션 스레드에서 베껴 온다
  void ask(const Scene& scene);

  srf_simulator::Simulator& simulator_;
  const std::vector<std::unique_ptr<RobotStation>>& robots_;
  RobotStation& robot_;
  const RobotFigure& figure_;
  const LinkCamera camera_;
  const ItemSource& known_;
  const Settings settings_;
  SeenItems seen_;
  std::atomic<int> asked_ = 0, failed_ = 0;
  std::jthread thread_;
};

}  // namespace openarm_recycling
