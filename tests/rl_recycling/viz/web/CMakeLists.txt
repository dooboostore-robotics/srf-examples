# rl_recycling 의 웹 Viz (../../run-viz-web.sh). ../../CMakeLists.txt 가 더한다. 패널은 각 라이브러리의 viz/ 가 준다 (두 번 더해도 된다)
set(_libs ${PROJECT_SOURCE_DIR}/../libs)
if(NOT TARGET srf_system_agent::srf_system_agent)
  add_subdirectory(${_libs}/srf-system-agent ${CMAKE_CURRENT_BINARY_DIR}/srf_system_agent)
endif()
foreach(lib realsense-srf lds03-srf opencr-srf srf-nav srf-system-agent srf-map srf-teleop srf-tf srf-localization srf-manipulation)
  add_subdirectory(${_libs}/${lib}/viz ${CMAKE_CURRENT_BINARY_DIR}/${lib}_viz)
endforeach()
add_executable(rl_recycling_viz_web main.cpp)
target_include_directories(rl_recycling_viz_web PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../engine)  # recycle action 코덱 (nodes/mission/mission_manager_node.hpp)
target_link_libraries(rl_recycling_viz_web PRIVATE srf_viz::web srf_manipulation::srf_manipulation  # mission_manager_node.hpp 가 moveit 헤더를 쓴다
  realsense_srf::viz_web lds03_srf::viz_web opencr_srf::viz_web srf_nav::viz_web srf_system_agent::viz_web srf_map::viz_web
  srf_teleop::viz_web srf_tf::viz_web srf_localization::viz_web srf_manipulation::viz_web)
target_compile_definitions(rl_recycling_viz_web PRIVATE RL_RECYCLING_VIZ_WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/www")
target_compile_options(rl_recycling_viz_web PRIVATE -Wall -Wextra -Wpedantic)
srf_engine_translations(rl_recycling_viz_web)  # ../artifacts/lang
