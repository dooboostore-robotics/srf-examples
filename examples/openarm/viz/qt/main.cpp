// Qt 화면: 두 팔의 관절과 관절 움직이기 · 멈추기 · 토크 (OpenArm), 붙은 아이폰들, 좌표, 진단. robot (진짜 팔) 이나 simulator 에 붙는다. 인자는 srf-viz 가 읽는다
#include <QApplication>

#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "core/arm_teleop.hpp"
#include "core/arms_model.hpp"
#include "iphone_srf_qt_plugin.hpp"
#include "openarm_srf/arms/arms_config.hpp"
#include "qt/openarm_srf_qt_plugin.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/lifecycle/lifecycle_service_client.hpp"
#include "srf_tf_qt_plugins.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/queue_dispatcher.hpp"
#include "srf_viz/qt/plugins/registry.hpp"
#include "srf_viz/qt/viz.hpp"
#include "srf_viz/qt/viz_cli.hpp"
#include "viz/core/phone_teleop_model.hpp"
#include "viz/qt/teleop/teleop_qt_plugin.hpp"

int main(int argc, char** argv) try {
  QApplication application(argc, argv);

  std::vector<std::string> servers;
  std::vector<char*> rest{argv[0]};
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--server" && i + 1 < argc) servers.emplace_back(argv[++i]);
    else rest.push_back(argv[i]);
  }
  argc = static_cast<int>(rest.size());
  argv = rest.data();

  srf_viz::qt::VizCliDefaults defaults;
  defaults.fixed_frame = "map";
  defaults.tab = "3d";
  defaults.plugins = "openarm,iphone_imu_arm_teleop,iphone,tf,diagnostics,apps";
  srf_viz::qt::VizOptions options;
  bool help = false;
  std::string error;
  if (!srf_viz::qt::parse_viz_options(argc, argv, defaults, options, help, error)) {
    std::fprintf(stderr, "[viz-qt] %s\n", error.c_str());
    return 1;
  }
  if (help) return 0;

  const auto config = options.config.empty() ? srf_engine::AppConfig() : srf_engine::AppConfig::load(options.config);
  const auto arms = config.config("arms") ? openarm_srf::ArmsConfig::load(config) : openarm_srf::ArmsConfig();
  std::unique_ptr<const openarm_srf::ArmCheck> check;
  try {
    check = std::make_unique<const openarm_srf::ArmCheck>(arms);
  } catch (const std::exception& problem) {
    std::fprintf(stderr, "[viz-qt] plans are not checked for collisions here, only by the arm when they are executed: %s\n", problem.what());
  }

  srf_engine::Context::Options app_options;
  app_options.network = srf_viz::qt::peer_network_options(options);
  app_options.network.name = "viz_qt";
  app_options.network.trust_known_apps = true;  // 붙은 App 에 팔 명령을 보낸다
  app_options.network.relay.enabled = false;
  app_options.executor_threads = 2;  // ArmTeleop 의 콜백은 팔의 답을 기다린다: 답을 읽는 스레드에서 돌면 안 된다
  for (const auto& server : servers) app_options.network.servers.emplace_back(server.find(':') == std::string::npos ? server + ":9000" : server, servers.size() == 1 ? options.server_public_key : std::string());
  app_options.packages = config.packages();  // URDF 메시
  app_options.lang = config.lang();
  app_options.remappings = openarm_srf::viz::ArmTeleop::remappings(arms);
  config.add_tool_network(app_options.network, options.peer_port != 0, options.security);
  srf_engine::App app(nullptr, app_options);

  srf_viz::qt::VizPluginRegistry registry;
  srf_engine::LifecycleServiceClient phone_teleop(app.context(), openarm::PhoneTeleopModel::kNode);
  srf_viz::core::QueueDispatcher screen;
  openarm_srf::viz::ArmsModel model(app.context(), arms, check.get(), screen, &phone_teleop);
  registry.add("openarm", [&] { return std::make_unique<openarm_srf::viz::OpenArmQtPlugin>(model, arms, screen); });
  if (const auto own = config.config("teleop")) registry.add(openarm::PhoneTeleopModel::kNode, [&, phones = openarm::PhoneTeleopModel::phones_of(*own)] { return std::make_unique<openarm::qt::IphoneImuArmTeleopQtPlugin>(phones, phone_teleop, model.mover(), arms); });
  else std::erase(options.plugins, openarm::PhoneTeleopModel::kNode);
  iphone_srf::viz::Iphones phones;
  if (const auto listed = config.config("phones")) for (const auto& [prefix, own] : listed->as_object()) phones.push_back({.prefix = prefix});
  if (phones.empty()) phones.emplace_back();
  iphone_srf::viz::register_qt_plugin(registry, std::move(phones));
  srf_tf::viz::register_qt_plugins(registry, options.plugins);
  srf_viz::qt::register_qt_plugins(registry, options.plugins);
  srf_viz::qt::Viz viz(app.context(), std::move(options), std::move(registry));
  if (!viz.initialize(error)) {
    std::fprintf(stderr, "[viz-qt] %s\n", error.c_str());
    return 1;
  }
  return viz.run();
} catch (const std::exception& error) {
  std::fprintf(stderr, "[viz-qt] %s\n", srf_viz::i18n::local_message(error).c_str());
  return 1;
}
