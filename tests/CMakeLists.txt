cmake_minimum_required(VERSION 3.25)
project(srf_examples_tests LANGUAGES CXX)

# 라이브러리 여러 개의 노드를 한 Context 에 실제로 띄워 보는 테스트 (라이브러리 하나의 단위 테스트는 각 libs/<이름>/tests).
# 테스트 프로젝트 = 폴더 하나 (<이름>/CMakeLists.txt 에서 srf_examples_test(<이름> <소스>…)). 돌리기: ./run.sh [이름]
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
set(SRF_BUILD_VIZ OFF)      # Qt 뷰어 · 터미널 뷰어는 안 쓴다 (웹 게이트웨이만)
set(SRF_BUILD_VIZ_TUI OFF)
add_subdirectory(../libs/srf-engine srf_engine_build)
add_subdirectory(../libs/srf-mux srf_mux_build)
add_subdirectory(../libs/srf-control srf_control_build)
add_subdirectory(../libs/srf-tf srf_tf_build)
add_subdirectory(../libs/srf-viz srf_viz_build)
add_subdirectory(../libs/srf-teleop srf_teleop_build)  # 웹 Viz 의 텔레옵 패널 (viz/)
add_subdirectory(../libs/srf-map srf_map_build)
add_subdirectory(../libs/srf-localization srf_localization_build)
add_subdirectory(../libs/srf-nav srf_nav_build)  # 웹 Viz 의 SLAM 패널 (지도 저장)
add_subdirectory(../libs/srf-point-cloud srf_point_cloud_build)
add_subdirectory(../libs/srf-point-cloud-reconstruction srf_point_cloud_reconstruction_build)
add_subdirectory(../libs/srf-cartographer srf_cartographer_build)
# 하드웨어 드라이버 (실기 장치 · 시뮬레이터의 대역 장치가 같은 드라이버 노드를 탄다)
add_subdirectory(../libs/opencr-srf opencr_srf_build)
add_subdirectory(../libs/lds03-srf lds03_srf_build)
add_subdirectory(../libs/iphone-srf iphone_srf_build)
add_subdirectory(../libs/android-srf android_srf_build)
add_subdirectory(../libs/picam-srf picam_srf_build)  # libcamera 가 있으면 picam_srf::device 도
add_subdirectory(../libs/realsense-srf realsense_srf_build)  # librealsense2 가 있으면 realsense_srf::device 도
add_subdirectory(../libs/srf-simulator srf_simulator_build)  # 첫 빌드는 MuJoCo 를 받아 빌드한다 (몇 분)
add_subdirectory(../libs/iphone-srf/sim iphone_srf_sim_build)  # 가짜 폰 (srf-simulator 뒤에 더해야 그 타깃을 본다)
add_subdirectory(../libs/android-srf/sim android_srf_sim_build)
add_subdirectory(../libs/picam-srf/sim picam_srf_sim_build)
set(SRF_BUILD_TOOLS OFF)  # srf::bag (MCAP 기록 · 재생) 만 — rgbd-slam 의 --record · rgbd_slam_replay
add_subdirectory(../libs/srf srf_bag_build)

enable_testing()
function(srf_examples_test name)
  add_executable(${name} ${ARGN} ${PROJECT_SOURCE_DIR}/../libs/srf-engine/tests/test_main.cpp)
  target_include_directories(${name} PRIVATE ${PROJECT_SOURCE_DIR}/../libs/srf-engine/tests)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

add_test(NAME service_events_are_sorted COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/service-events/check.py)  # 새 서비스는 "내용을 보여도 됨 / 뺌" 을 정해야 한다

add_subdirectory(points-map-surface)
add_subdirectory(rgbd-slam)
add_subdirectory(simulator)
add_subdirectory(arm-planning)
add_subdirectory(rl_recycling)
add_subdirectory(robot-description)
add_subdirectory(robot-cameras)
add_subdirectory(smoke)
