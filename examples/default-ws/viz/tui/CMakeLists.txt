# srf_default_ws 전용 터미널 Viz 앱. srf/build에서
#   -DSRF_VIZ_TUI_PROJECT_DIR=<this dir>
# 로 추가된다. srf-viz TUI 기본 기능 (지도 · 토픽 · 로그 · 진단 · Apps) 에 라이브러리 기능을 더한 것이다.
set(_libs ${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs)
# 하드웨어 드라이버 탭 (realsense · lds03 · opencr): 드라이버 저장소의 viz/
foreach(driver realsense lds03 opencr)
  add_subdirectory("${_libs}/${driver}-srf/viz" "${CMAKE_CURRENT_BINARY_DIR}/${driver}_srf_viz")
endforeach()
# 텔레옵 (teleop) · 주행 · 지도 (slam · navigation) · TF · odom · 마커 · 장비 자원 (resources)
if(NOT TARGET srf_system_agent::srf_system_agent)
  add_subdirectory("${_libs}/srf-system-agent" "${CMAKE_CURRENT_BINARY_DIR}/srf_system_agent")
endif()
foreach(lib srf-teleop srf-nav srf-tf srf-localization srf-map srf-system-agent)
  string(REPLACE "-" "_" lib_id "${lib}")
  add_subdirectory("${_libs}/${lib}/viz" "${CMAKE_CURRENT_BINARY_DIR}/${lib_id}_viz")
endforeach()

add_executable(srf_default_ws_viz_tui main.cpp)
target_link_libraries(srf_default_ws_viz_tui PRIVATE srf_viz::features_tui
  realsense_srf::viz_tui lds03_srf::viz_tui opencr_srf::viz_tui
  srf_teleop::viz_tui srf_nav::viz_tui srf_tf::viz_tui srf_localization::viz_tui srf_map::viz_tui srf_system_agent::viz_tui)
target_compile_options(srf_default_ws_viz_tui PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(srf_default_ws_viz_tui PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/viz/tui")
