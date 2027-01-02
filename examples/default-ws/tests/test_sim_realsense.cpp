#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>

#include "realsense_srf/simulator/hardware/simulated_realsense_hardware.hpp"
#include "robots/waffle_pi_arm.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_simulator/config/world_config.hpp"

#include "test_framework.hpp"

// default-ws 로봇 (WafflePiArm 의 CameraMount) 에 realsense-srf 의 시뮬 D435 를 붙이면 실기와 같은 형식으로 영상이 나온다:
//   컬러 = JPEG (실기 RealSenseHardware 처럼), 깊이 = 깊이 센서 크기 (D435 640x360) 16UC1, 한 번 가져가면 다음 프레임까지 없다
SRF_TEST(sim_realsense_renders_color_and_depth) {
  const auto app = srf_engine::AppConfig::load(std::string(SRF_DEFAULT_WS_CONFIGS_DIR) + "/app.yaml");
  srf_simulator::World world(srf_simulator::WorldConfig::load(std::string(SRF_DEFAULT_WS_CONFIGS_DIR) + "/simulator/worlds/maze.yaml", srf_simulator::with_simulator_package(app.paths())),
                             [](const srf_simulator::RobotConfig& config) { return std::make_unique<srf_default_ws::sim::WafflePiArm>(config, false, 42); });
  auto* model = dynamic_cast<srf_default_ws::sim::WafflePiArm*>(world.find("srf_default_ws"));
  CHECK(model != nullptr);
  if (model == nullptr) return;
  realsense_srf::simulator::SimulatedRealSenseOptions options;
  options.urdf_path = SRF_DEFAULT_WS_URDF_PATH;
  options.noisy = false;
  options.width = 64;
  options.height = 48;
  realsense_srf::simulator::SimulatedRealSenseHardware camera(options);
  camera.attach(*model, nullptr, &world);
  camera.start();
  // 렌더는 워커 스레드가 한다: 프레임이 나올 때까지 (최대 3 초) 월드를 돌린다
  std::optional<realsense_srf::RealSenseImage> color, depth;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while ((!color || !depth) && std::chrono::steady_clock::now() < deadline) {
    world.step(0.05);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (!color) color = camera.take_color();
    if (!depth) depth = camera.take_depth();
  }
  CHECK(color.has_value());
  CHECK(depth.has_value());
  if (color && depth) {
    CHECK_EQ(64u, color->width);
    CHECK_EQ(48u, color->height);
    CHECK_EQ(std::string("jpeg"), color->encoding);
    CHECK(!color->data.empty());
    CHECK_EQ(std::string("16UC1"), depth->encoding);
    CHECK_EQ(640u, depth->width);
    CHECK_EQ(360u, depth->height);
    CHECK_EQ(640u * 2u, depth->step);
    CHECK_EQ(640u * 360u * 2u, depth->data.size());
    bool has_depth = false;
    for (std::size_t index = 0; index < depth->data.size(); index += 2) {
      const auto millimeters = static_cast<std::uint16_t>(depth->data[index] | (depth->data[index + 1] << 8));
      if (millimeters > 0) {
        has_depth = true;
        break;
      }
    }
    CHECK(has_depth);
  }
  // 멈춘 뒤: 멈추기 전에 그려 둔 마지막 한 장은 남아 있을 수 있다 (가져가서 비운다). 그다음에는 새 프레임이 없다
  camera.stop();
  (void)camera.take_color();
  (void)camera.take_depth();
  CHECK(!camera.take_color().has_value());
  CHECK(!camera.take_depth().has_value());
  const auto stats = camera.stats();
  CHECK(stats.frames > 0);
  CHECK_EQ(std::string("sim"), stats.serial);
}
