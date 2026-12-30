// 터미널 화면: 팔 계획 (moveit) · 3D 지도 · TF · 장치. 앱 (real · simulator) 에 붙는다
#include <cstdio>
#include <memory>

#include "srf_viz/tui/plugins/default_tui_plugins.hpp"
#include "tui/frames_plugin.hpp"
#include "tui/map_surface_plugin.hpp"
#include "tui/moveit_plugin.hpp"
#include "tui/opencr_plugin.hpp"
#include "tui/realsense_plugin.hpp"
#include "srf_viz/tui/launch/command_line.hpp"
#include "srf_viz/tui/launch/launcher.hpp"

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
  srf_viz::tui::PluginRegistry registry;
  srf_viz::features::DefaultTuiPlugins::add_to(registry);
  registry.add("moveit", [] { return std::make_unique<srf_manipulation::viz::MoveitTuiPlugin>(); });
  registry.add("tf", [] { return std::make_unique<srf_tf::viz::FramesTuiPlugin>(); });
  registry.add("map_surface", [] { return std::make_unique<srf_map::viz::MapSurfaceTuiPlugin>(); });
  registry.add("opencr", [] { return std::make_unique<opencr_srf::viz::OpenCrTuiPlugin>(); });
  registry.add("realsense", [] { return std::make_unique<realsense_srf::viz::RealSenseTuiPlugin>(); });
  if (parsed.options.title.empty()) parsed.options.title = "manipulator viz";
  return srf_viz::tui::Launcher(parsed.options, std::move(registry)).run();
}
