// 웹 화면: 두 팔의 모양과 좌표, 관절 값과 관절 움직이기 (openarm-srf/viz), 붙은 아이폰들과 그것으로 팔 움직이기 (front/teleop), 화면을 연 기기의 센서 (browser-srf). robot (진짜 팔) 이나 simulator 에 붙는다
#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <utility>

#include "browser_srf_web_plugin.hpp"
#include "core/arm_teleop.hpp"
#include "iphone_srf_web_plugin.hpp"
#include "openarm_srf/arms/arms_config.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_tf_web_plugins.hpp"
#include "srf_viz/web/viz_web.hpp"
#include "srf_viz/web/viz_web_cli.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"
#include "viz/web/iphone_imu_arm_teleop_web_plugin.hpp"
#include "web/openarm_srf_web_plugin.hpp"

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  options.overlay_root = OPENARM_VIZ_WEB_ROOT;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  if (help) return 0;

  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);

  srf_engine::Context::Options app_options;
  app_options.network.name = "viz_web";
  app_options.network.trust_known_apps = true;  // 붙은 App 에 팔 명령을 보낸다
  app_options.executor_threads = 2;             // ArmTeleop 의 콜백은 팔의 답을 기다린다: 답을 읽는 스레드에서 돌면 안 된다
  if (!options.robot_host.empty()) app_options.network.add_server(options.robot_host, options.robot_port, options.server_public_key);
  app_options.packages = config.packages();  // URDF 메시 (/package/…)
  app_options.lang = config.lang();
  config.add_tool_network(app_options.network, false, options.security);
  const auto arms = config.config("arms") ? openarm_srf::ArmsConfig::load(config) : openarm_srf::ArmsConfig();
  app_options.remappings = openarm_srf::viz::ArmTeleop::remappings(arms);
  srf_engine::App app(nullptr, app_options);
  srf_engine::LifecycleServiceClient phone_teleop(app.context(), "iphone_imu_arm_teleop");

  std::unique_ptr<const openarm_srf::ArmCheck> check;
  try {
    check = std::make_unique<const openarm_srf::ArmCheck>(arms);
  } catch (const std::exception& problem) {
    std::fprintf(stderr, "[viz-web] plans are not checked for collisions here, only by the arm when they are executed: %s\n", problem.what());
  }
  openarm_srf::viz::ArmTeleop arm_teleop(app.context(), arms, check.get(), &phone_teleop);

  srf_viz::web::VizWebPluginRegistry registry;
  openarm_srf::viz::register_web_plugin(registry, arm_teleop);
  if (const auto teleop = config.config("teleop")) registry.add("iphone_imu_arm_teleop", [own = *teleop, &phone_teleop] { return std::make_unique<openarm::IphoneImuArmTeleopWebPlugin>(own, phone_teleop); });
  srf_tf::viz::register_web_plugins(registry, {"tf"});
  iphone_srf::viz::Iphones phones;
  if (const auto listed = config.config("phones")) for (const auto& [prefix, own] : listed->as_object()) phones.push_back({.prefix = prefix});
  if (!phones.empty()) iphone_srf::viz::register_web_plugin(registry, std::move(phones));
  browser_srf::viz::register_web_plugin(registry);  // 이 화면을 연 폰 · PC 의 센서를 토픽으로 (탭 "입력"). 팔은 아직 안 듣는다
  srf_viz::web::register_web_plugins(registry, {"diagnostics"});

  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "[viz-web] %s\n", error.c_str());
    return 1;
  }
  return web.run();
}
