# iphone-slam: 아이폰 하나만으로 SLAM (RealSense · 바퀴 · 라이다 없이). examples/rgbd-slam 의 실기 구성을 본떴다.
#   독립 프로젝트: 이 폴더만으로 빌드한다 (./build.sh)
cmake_minimum_required(VERSION 3.25)
project(iphone_slam LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(_libs ${CMAKE_CURRENT_SOURCE_DIR}/../../libs)

set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
set(SRF_BUILD_VIZ OFF)      # 웹 뷰어만 쓴다
set(SRF_BUILD_VIZ_TUI OFF)
foreach(lib srf-engine srf-tf srf-point-cloud srf-viz srf-map srf-localization srf-nav srf-point-cloud-reconstruction srf-cartographer)
  add_subdirectory(${_libs}/${lib} ${CMAKE_CURRENT_BINARY_DIR}/${lib})
endforeach()
add_subdirectory(${_libs}/iphone-srf ${CMAKE_CURRENT_BINARY_DIR}/iphone-srf)

add_executable(iphone_slam real/main.cpp)
target_link_libraries(iphone_slam PRIVATE srf_engine::srf_engine srf_tf::srf_tf srf_map::srf_map srf_localization::srf_localization
  srf_point_cloud::srf_point_cloud srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_cartographer::srf_cartographer iphone_srf::iphone_srf)
target_compile_options(iphone_slam PRIVATE -Wall -Wextra -Wpedantic)

# 웹 Viz: 지도 · TF · SLAM 패널 · iPhone 패널 · 3D 탭의 실시간 점 구름
foreach(lib srf-map srf-tf srf-localization srf-nav)
  add_subdirectory(${_libs}/${lib}/viz ${CMAKE_CURRENT_BINARY_DIR}/${lib}_viz)
endforeach()
add_subdirectory(${_libs}/iphone-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/iphone-srf_viz)
add_executable(iphone_slam_viz_web viz/web/main.cpp)
target_link_libraries(iphone_slam_viz_web PRIVATE srf_viz::web srf_map::viz_web srf_tf::viz_web srf_localization::viz_web srf_nav::viz_web iphone_srf::viz_web)
target_compile_definitions(iphone_slam_viz_web PRIVATE IPHONE_SLAM_VIZ_WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/viz/web")
target_compile_options(iphone_slam_viz_web PRIVATE -Wall -Wextra -Wpedantic)
srf_viz_web_library(iphone_slam_viz_web "${CMAKE_CURRENT_SOURCE_DIR}")  # viz/web/front/*.ts → artifacts/viz/web/iphone_slam.js
srf_engine_translations(iphone_slam_viz_web)  # artifacts/lang
