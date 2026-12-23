# srf_recycling_ws 전용 웹 Viz 앱/플러그인. srf/build에서
#   -DSRF_VIZ_WEB_PROJECT_DIR=<this dir>
# 로 추가된다. HTTP 게이트웨이는 srf_viz::web 코어를 그대로 쓴다.

add_executable(srf_recycling_ws_viz_web main.cpp)
target_link_libraries(srf_recycling_ws_viz_web PRIVATE srf_viz::web srf_manipulation::srf_manipulation)  # mission_manager.hpp 가 moveit 헤더를 쓴다
target_include_directories(srf_recycling_ws_viz_web PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../../engine")  # recycle action 코덱 (engine/nodes/mission/mission_manager_node.hpp)
# 하드웨어 드라이버 패널 (realsense · lds03 · opencr): 드라이버 저장소의 viz/ 를 이 빌드에 더한다 (드라이버 README "Viewer plugins").
foreach(driver realsense lds03 opencr)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/${driver}-srf/viz" "${CMAKE_CURRENT_BINARY_DIR}/${driver}_srf_viz")
endforeach()
target_link_libraries(srf_recycling_ws_viz_web PRIVATE realsense_srf::viz_web lds03_srf::viz_web opencr_srf::viz_web)
# 주행·지도 패널 (slam · navigation · mapeditor): srf-nav 의 viz/ (srf-nav README "Viewer plugins")
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-nav/viz" "${CMAKE_CURRENT_BINARY_DIR}/srf_nav_viz")
target_link_libraries(srf_recycling_ws_viz_web PRIVATE srf_nav::viz_web)
# 장비 자원 · 웹 터미널 패널 (resources): srf-system-agent 와 그 viz/
if(NOT TARGET srf_system_agent::srf_system_agent)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-system-agent" "${CMAKE_CURRENT_BINARY_DIR}/srf_system_agent")
endif()
# 라이브러리가 이미 다른 뷰어(먼저 처리된 프로젝트)에서 더해졌으면 그때 없던 패널 대상이 빠져 있다 — viz/ 를 다시 더한다 (대상마다 한 번만 정의)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-system-agent/viz" "${CMAKE_CURRENT_BINARY_DIR}/srf_system_agent_viz")
target_link_libraries(srf_recycling_ws_viz_web PRIVATE srf_system_agent::viz_web)
# 지도 표시 (map) · 지도 마커 · 구역 패널 (markers): srf-map 의 viz/ (노드 서비스만 부르므로 라이브러리는 필요 없다)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-map/viz" "${CMAKE_CURRENT_BINARY_DIR}/srf_map_viz")
target_link_libraries(srf_recycling_ws_viz_web PRIVATE srf_map::viz_web)
# 스케줄 패널 (scheduler): srf-scheduler 의 viz/ (노드 서비스만 부르므로 라이브러리는 필요 없다)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-scheduler/viz" "${CMAKE_CURRENT_BINARY_DIR}/srf_scheduler_viz")
target_link_libraries(srf_recycling_ws_viz_web PRIVATE srf_scheduler::viz_web)
# 텔레옵 패널 (teleop): srf-teleop 의 viz/ (토픽만 내므로 라이브러리는 필요 없다)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-teleop/viz" "${CMAKE_CURRENT_BINARY_DIR}/srf_teleop_viz")
target_link_libraries(srf_recycling_ws_viz_web PRIVATE srf_teleop::viz_web)
# TF · 로봇 모델 표시 (tf): srf-tf 의 viz/ (토픽만 읽으므로 라이브러리는 필요 없다)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-tf/viz" "${CMAKE_CURRENT_BINARY_DIR}/srf_tf_viz")
target_link_libraries(srf_recycling_ws_viz_web PRIVATE srf_tf::viz_web)
# odom · 지나온 길 표시 (odometry): srf-localization 의 viz/ (토픽만 읽으므로 라이브러리는 필요 없다)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../../libs/srf-localization/viz" "${CMAKE_CURRENT_BINARY_DIR}/srf_localization_viz")
target_link_libraries(srf_recycling_ws_viz_web PRIVATE srf_localization::viz_web)
target_compile_definitions(srf_recycling_ws_viz_web PRIVATE
  SRF_RECYCLING_WS_VIZ_WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/www")
target_compile_options(srf_recycling_ws_viz_web PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(srf_recycling_ws_viz_web PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/viz/web"
)
