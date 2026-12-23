cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# srf libraries (git submodules under libs/). The engine goes first: every other library
# then uses this srf_engine::srf_engine instead of fetching its own.
set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/libs/srf-engine" CACHE PATH "srf-engine checkout")
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf)             # the srf command (build/libs/srf/srf) and srf::bag
add_subdirectory(libs/srf-nav)         # srf_nav::srf_nav
add_subdirectory(libs/lds03-srf)       # lds03_srf::lds03_srf
set(SRF_BUILD_VIZ OFF)                 # Qt viewer: turn on if Qt6 is installed
set(SRF_BUILD_VIZ_TUI OFF)             # terminal viewer: turn on to get it (downloads FTXUI)
add_subdirectory(libs/srf-viz)         # viewers
add_subdirectory(libs/srf-teleop)      # srf_teleop::viz_web: driving from the web viewer

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE srf_nav::srf_nav lds03_srf::lds03_srf)   # srf_engine::srf_engine comes with them

add_executable(my_robot_viz viz.cpp)   # the web viewer
target_link_libraries(my_robot_viz PRIVATE srf_viz::web srf_teleop::viz_web)
