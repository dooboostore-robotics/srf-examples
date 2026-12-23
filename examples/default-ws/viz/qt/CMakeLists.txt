# srf_default_ws 전용 Viz 플러그인/앱. srf/build에서
#   -DSRF_VIZ_PROJECT_DIR=<this dir>
# 로 추가된다. Pi의 srf_default_ws 빌드에는 Qt가 필요 없다.

add_library(srf_default_ws_viz_plugins STATIC
  plugins/project_panel.cpp
  plugins/moveit_plugin.cpp
  plugins/rl_nav_plugin.cpp
  plugins/ai_plugin.cpp
  plugins/camera_plugin.cpp
)
target_include_directories(srf_default_ws_viz_plugins PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(srf_default_ws_viz_plugins PUBLIC srf_viz::qt srf_viz::qt_plugins srf_manipulation::srf_manipulation)  # moveit_plugin: move_action

# 하드웨어 드라이버 패널 (realsense · lds03 · opencr): 드라이버 저장소의 viz/ 를 이 빌드에 더한다 (드라이버 README "Viewer plugins").
foreach(driver realsense lds03 opencr)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/${driver}-srf/viz" "${CMAKE_CURRENT_BINARY_DIR}/${driver}_srf_viz")
endforeach()
# 주행·지도 패널 (slam · navigation) 은 srf-nav, 팔 패널 (manipulator) 은 srf-manipulation 의 viz/ (각 README "Viewer plugins")
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-nav/viz" "${CMAKE_CURRENT_BINARY_DIR}/srf_nav_viz")
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-manipulation/viz" "${CMAKE_CURRENT_BINARY_DIR}/srf_manipulation_viz")
target_compile_options(srf_default_ws_viz_plugins PRIVATE -Wall -Wextra -Wpedantic)

add_executable(srf_default_ws_viz_app main.cpp)
# 텔레옵 (teleop, srf-teleop) · TF 트리 (tf) · odom (odometry) · 마커 · 3D 지도 (markers · map_surface): 토픽 · 서비스만 쓰는 패널 (srf-tf · srf-localization · srf-map 의 viz/)
foreach(lib srf-teleop srf-tf srf-localization srf-map)
  string(REPLACE "-" "_" lib_id "${lib}")
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/${lib}/viz" "${CMAKE_CURRENT_BINARY_DIR}/${lib_id}_viz")
endforeach()
target_link_libraries(srf_default_ws_viz_app PRIVATE srf_viz::qt srf_default_ws_viz_plugins
  realsense_srf::viz_qt lds03_srf::viz_qt opencr_srf::viz_qt srf_nav::viz_qt srf_manipulation::viz_qt
  srf_teleop::viz_qt srf_tf::viz_qt srf_localization::viz_qt srf_map::viz_qt)
target_compile_options(srf_default_ws_viz_app PRIVATE -Wall -Wextra -Wpedantic)
# 장비 자원 · 웹 터미널 패널 (resources): srf-system-agent 와 그 viz/
if(NOT TARGET srf_system_agent::srf_system_agent)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-system-agent" "${CMAKE_CURRENT_BINARY_DIR}/srf_system_agent")
endif()
# 라이브러리가 이미 다른 뷰어(먼저 처리된 프로젝트)에서 더해졌으면 그때 없던 패널 대상이 빠져 있다 — viz/ 를 다시 더한다 (대상마다 한 번만 정의)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-system-agent/viz" "${CMAKE_CURRENT_BINARY_DIR}/srf_system_agent_viz")
target_link_libraries(srf_default_ws_viz_app PRIVATE srf_system_agent::viz_qt)
set_target_properties(srf_default_ws_viz_app PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/viz/qt"
)
