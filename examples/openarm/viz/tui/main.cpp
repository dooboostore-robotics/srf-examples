// 터미널 화면: 두 팔의 관절과 관절 움직이기 · 멈추기 · 토크 (OpenArm), 붙은 아이폰들, 좌표, 진단. robot (진짜 팔) 이나 simulator 에 붙는다
#include <cstdio>
#include <exception>
#include <memory>
#include <utility>

#include "core/arm_teleop.hpp"
#include "openarm_srf/arms/arms_config.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/tui/launch/command_line.hpp"
#include "srf_viz/tui/launch/launcher.hpp"
#include "srf_viz/tui/plugins/default_tui_plugins.hpp"
#include "tui/frames_plugin.hpp"
#include "tui/iphone_plugin.hpp"
#include "tui/openarm_plugin.hpp"

int main(int argc, char** argv) {
  auto parsed = srf_viz::tui::CommandLine::parse(argc, argv);
  if (parsed.help) {
    std::fputs(srf_viz::tui::CommandLine::usage(argv[0]).c_str(), stdout);
    return 0;
  }
  if (!parsed.error.empty()) {
    std::fprintf(stderr, "[viz-tui] %s\n%s", parsed.error.c_str(), srf_viz::tui::CommandLine::usage(argv[0]).c_str());
    return 1;
  }
  srf_engine::AppConfig config;
  openarm_srf::ArmsConfig arms;
  try {
    if (!parsed.options.config.empty()) config = srf_engine::AppConfig::load(parsed.options.config);
    if (config.config("arms")) arms = openarm_srf::ArmsConfig::load(config);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[viz-tui] %s\n", srf_viz::i18n::local_message(error).c_str());
    return 1;
  }
  std::unique_ptr<const openarm_srf::ArmCheck> check;
  try {
    check = std::make_unique<const openarm_srf::ArmCheck>(arms);
  } catch (const std::exception& problem) {
    std::fprintf(stderr, "[viz-tui] plans are not checked for collisions here, only by the arm when they are executed: %s\n", problem.what());
  }

  auto& context = parsed.options.context;
  context.executor_threads = 2;  // ArmTeleop 의 콜백은 팔의 답을 기다린다: 답을 읽는 스레드에서 돌면 안 된다
  context.packages = config.packages();
  context.remappings = openarm_srf::viz::ArmTeleop::remappings(arms);

  srf_viz::tui::PluginRegistry registry;
  registry.add("openarm", [&arms, &check] { return std::make_unique<openarm_srf::viz::OpenArmTuiPlugin>(arms, check.get(), "iphone_imu_arm_teleop"); });
  iphone_srf::viz::Iphones phones;
  if (const auto listed = config.config("phones")) for (const auto& [prefix, own] : listed->as_object()) phones.push_back({.prefix = prefix});
  if (!phones.empty()) registry.add("iphone", [phones] { return std::make_unique<iphone_srf::viz::IphoneTuiPlugin>(phones); });
  registry.add("tf", [] { return std::make_unique<srf_tf::viz::FramesTuiPlugin>(); });
  srf_viz::features::DefaultTuiPlugins::add_to(registry);
  if (parsed.options.title.empty() || parsed.options.title == "srf viz") parsed.options.title = "openarm viz";
  return srf_viz::tui::Launcher(parsed.options, std::move(registry)).run();
}
