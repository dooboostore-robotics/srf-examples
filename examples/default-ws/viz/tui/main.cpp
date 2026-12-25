// default-ws 터미널 Viz: srf-viz TUI 기본 기능 + 라이브러리 기능 (드라이버 · srf-nav · srf-tf · srf-localization · srf-map · srf-system-agent).
//   srf-viz 의 src/tui/launch/main.cpp 와 같고 registry 에 더하는 것만 다르다.
#include <cstdio>
#include <memory>

#include "core/drone_profile.hpp"
#include "core/ground_profile.hpp"
#include "srf_viz/tui/plugins/default_tui_plugins.hpp"
#include "srf_viz/tui/launch/command_line.hpp"
#include "srf_viz/tui/launch/launcher.hpp"
#include "tui/frames_plugin.hpp"
#include "tui/lds03_plugin.hpp"
#include "tui/map_surface_plugin.hpp"
#include "tui/maps_plugin.hpp"
#include "tui/markers_plugin.hpp"
#include "tui/navigation_plugin.hpp"
#include "tui/odometry_plugin.hpp"
#include "tui/opencr_plugin.hpp"
#include "tui/realsense_plugin.hpp"
#include "tui/resources_plugin.hpp"
#include "tui/slam_plugin.hpp"
#include "tui/teleop_plugin.hpp"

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
  registry.add("teleop", [] { return std::make_unique<srf_teleop::viz::TeleopTuiPlugin>(std::make_unique<srf_teleop::viz::GroundProfile>(), "d"); });
  registry.add("teleop_drone", [] { return std::make_unique<srf_teleop::viz::TeleopTuiPlugin>(std::make_unique<srf_teleop::viz::DroneProfile>(), "u"); }, false);
  registry.add("slam", [] { return std::make_unique<srf_nav::viz::SlamTuiPlugin>(); });
  registry.add("maps", [] { return std::make_unique<srf_map::viz::MapsTuiPlugin>(); });
  registry.add("navigation", [] { return std::make_unique<srf_nav::viz::NavigationTuiPlugin>(); });
  registry.add("tf", [] { return std::make_unique<srf_tf::viz::FramesTuiPlugin>(); });
  registry.add("odometry", [] { return std::make_unique<srf_localization::viz::OdometryTuiPlugin>(); });
  registry.add("map_surface", [] { return std::make_unique<srf_map::viz::MapSurfaceTuiPlugin>(); });
  registry.add("markers", [] { return std::make_unique<srf_map::viz::MarkersTuiPlugin>(); });
  registry.add("resources", [] { return std::make_unique<srf_system_agent::viz::ResourcesTuiPlugin>(); });
  registry.add("opencr", [] { return std::make_unique<opencr_srf::viz::OpenCrTuiPlugin>(); });
  registry.add("lds03", [] { return std::make_unique<lds03_srf::viz::Lds03TuiPlugin>(); });
  registry.add("realsense", [] { return std::make_unique<realsense_srf::viz::RealSenseTuiPlugin>(); });
  return srf_viz::tui::Launcher(parsed.options, std::move(registry)).run();
}
