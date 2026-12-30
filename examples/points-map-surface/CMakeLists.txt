# points · map_surface ws: recycling-ws · default-ws 와 무관한 독립 프로젝트 (라이브러리는 libs/ 만 쓴다)
cmake_minimum_required(VERSION 3.25)
project(points_map_surface_ws LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(_libs ${CMAKE_CURRENT_SOURCE_DIR}/../../libs)

set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
set(SRF_BUILD_VIZ OFF)  # 웹 뷰어만 쓴다
set(SRF_BUILD_VIZ_TUI OFF)
foreach(lib srf-engine srf-mux srf-control srf-tf srf-viz srf-teleop srf-map srf-localization srf-nav srf-point-cloud srf-point-cloud-reconstruction srf-cartographer opencr-srf lds03-srf realsense-srf srf-simulator)  # srf-simulator: 첫 빌드는 MuJoCo 를 받아 빌드한다 (몇 분)
  add_subdirectory(${_libs}/${lib} ${CMAKE_CURRENT_BINARY_DIR}/${lib})
endforeach()
enable_testing()

# 1) ctest: 재구성 노드 + cartographer 를 한 Context 에 띄우고 만든 스캔 · 클라우드를 흘린다
add_executable(points_map_surface tests/points_map_surface.cpp ${_libs}/srf-engine/tests/test_main.cpp)
target_include_directories(points_map_surface PRIVATE ${_libs}/srf-engine/tests)
target_compile_options(points_map_surface PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME points_map_surface COMMAND points_map_surface)
target_link_libraries(points_map_surface PRIVATE srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_cartographer::srf_cartographer)

# 2) 로봇 스택 (engine/): 하드웨어 장치 (OpenCR · LDS · RealSense — 실기든 시뮬레이터의 대역이든) 를 받아 드라이버 노드와 로봇 스택을 띄운다
add_library(points_map_surface_engine STATIC engine/engine.cpp)
target_include_directories(points_map_surface_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(points_map_surface_engine PUBLIC srf_engine::srf_engine srf_control::srf_control PRIVATE srf_mux::srf_mux srf_tf::srf_tf srf_localization::srf_localization srf_map::srf_map
  srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_cartographer::srf_cartographer srf_nav::srf_nav
  opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf)
target_compile_options(points_map_surface_engine PRIVATE -Wall -Wextra -Wpedantic)

# 3) 시뮬레이터 (진실 화면 창, --headless 면 창 없이) — recycling-ws/simulator 와 같은 짜임 (./run-simulator.sh):
#    world (월드 → 메시) · render (3D 렌더러, CPU · GPU) · robots (로봇마다 파일 하나) · hardwares (실기 장치의 대역) · view (진실 화면 · 창) · panels
find_package(Qt6 6.4 REQUIRED COMPONENTS Core Gui Widgets OPTIONAL_COMPONENTS OpenGLWidgets)
# macOS SDK 에는 AGL.framework 가 없다 — Qt 가 WrapOpenGL 에 다시 넣는 것을 걷어낸다 (recycling-ws 와 같은 처리)
if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)
  get_target_property(_points_map_surface_wrap_libs WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
  if(_points_map_surface_wrap_libs)
    list(FILTER _points_map_surface_wrap_libs EXCLUDE REGEX "AGL")
    set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES INTERFACE_LINK_LIBRARIES "${_points_map_surface_wrap_libs}")
  endif()
endif()
# 하드웨어 레포의 시뮬 플러그인 (srf-simulator · Qt 뒤에 더해야 그 타깃을 본다): RealSense (+ 화면 탭) · LDS-03 · OpenCR
add_subdirectory(${_libs}/realsense-srf/simulator realsense_srf_simulator_build)
add_subdirectory(${_libs}/lds03-srf/simulator lds03_srf_simulator_build)
add_subdirectory(${_libs}/opencr-srf/simulator opencr_srf_simulator_build)

# 시뮬레이터: 월드 하나에 로봇 여러 대 (로봇마다 App). 렌더 · 진실 화면 = srf-simulator (render · scene), 장치 = 하드웨어 레포의 sim/
add_executable(points_map_surface_simulator simulator/main.cpp
  simulator/world/points_map_surface_world.cpp
  simulator/robots/turtlebot.cpp simulator/robots/turtlebot_manipulator.cpp simulator/robots/drone.cpp)
target_include_directories(points_map_surface_simulator PRIVATE simulator)
target_link_libraries(points_map_surface_simulator PRIVATE points_map_surface_engine srf_simulator::assets srf_simulator::robots srf_simulator::scene srf_tf::srf_tf Qt6::Widgets
  opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf
  opencr_srf::simulator lds03_srf::simulator realsense_srf::simulator realsense_srf::simulator_qt)
target_compile_definitions(points_map_surface_simulator PRIVATE POINTS_MAP_SURFACE_DESCRIPTION_DIR="${CMAKE_CURRENT_SOURCE_DIR}/engine/description"
  POINTS_MAP_SURFACE_CONFIGS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/configs"
  POINTS_MAP_SURFACE_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts"
  POINTS_MAP_SURFACE_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/maps")
target_compile_options(points_map_surface_simulator PRIVATE -Wall -Wextra -Wpedantic)

# 4) 웹 Viz: 지도 · TF · SLAM 패널 · 텔레옵 + map_surface (3D 탭) — ./run-viz-web.sh
foreach(lib srf-map srf-tf srf-localization srf-nav realsense-srf lds03-srf opencr-srf)  # 라이브러리마다의 viz/ (두 번 더해도 된다)
  add_subdirectory(${_libs}/${lib}/viz ${CMAKE_CURRENT_BINARY_DIR}/${lib}_viz)
endforeach()
add_executable(points_map_surface_viz_web viz/web/main.cpp)
target_link_libraries(points_map_surface_viz_web PRIVATE srf_viz::web srf_teleop::viz_web srf_map::viz_web srf_tf::viz_web srf_localization::viz_web srf_nav::viz_web realsense_srf::viz_web lds03_srf::viz_web opencr_srf::viz_web)
target_compile_options(points_map_surface_viz_web PRIVATE -Wall -Wextra -Wpedantic)

# 5) 시뮬레이터에 붙어 몰고 · 보고 · 저장하는 확인 (ctest 가 아니다 — ./tests/sim.sh 가 시뮬레이터를 띄우고 이걸 돌린다)
add_executable(points_map_surface_sim_check tests/sim_check.cpp)
target_link_libraries(points_map_surface_sim_check PRIVATE srf_map::srf_map srf_nav::srf_nav)  # 8) 주행: navigate_to_pose 액션
target_compile_options(points_map_surface_sim_check PRIVATE -Wall -Wextra -Wpedantic)
