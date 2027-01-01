cmake_minimum_required(VERSION 3.25)
project(multi_control_ws LANGUAGES CXX)

# 로봇 2대를 한 viz 서버로 조종하는 ws (recycling-ws 와 같은 짜임). 라이브러리는 ../../libs 만 쓴다
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_EXAMPLES OFF)
# Qt 뷰어 · 터미널 뷰어는 부를 때만 (./build.sh viz-qt · viz-tui 가 켠다). 웹 게이트웨이는 늘
option(MULTI_CONTROL_BUILD_VIZ_QT "Qt viz (viz/qt)" OFF)
option(MULTI_CONTROL_BUILD_VIZ_TUI "터미널 viz (viz/tui)" OFF)
set(SRF_BUILD_VIZ ${MULTI_CONTROL_BUILD_VIZ_QT})
set(SRF_BUILD_VIZ_TUI ${MULTI_CONTROL_BUILD_VIZ_TUI})
add_subdirectory(../../libs/srf-engine srf_engine_build)
add_subdirectory(../../libs/srf-mux srf_mux_build)
add_subdirectory(../../libs/srf-control srf_control_build)
add_subdirectory(../../libs/srf-tf srf_tf_build)
add_subdirectory(../../libs/srf-viz srf_viz_build)
add_subdirectory(../../libs/srf-teleop srf_teleop_build)  # 텔레옵 패널 (viz/)
add_subdirectory(../../libs/srf-map srf_map_build)
add_subdirectory(../../libs/srf-localization srf_localization_build)
add_subdirectory(../../libs/srf-nav srf_nav_build)  # 웹 Viz 의 SLAM 패널 (지도 저장)
add_subdirectory(../../libs/srf-point-cloud-reconstruction srf_point_cloud_reconstruction_build)
add_subdirectory(../../libs/srf-cartographer srf_cartographer_build)
# 하드웨어 드라이버 (실기 장치 · 시뮬레이터의 대역 장치가 같은 드라이버 노드를 탄다)
add_subdirectory(../../libs/opencr-srf opencr_srf_build)
add_subdirectory(../../libs/lds03-srf lds03_srf_build)
add_subdirectory(../../libs/iphone-srf iphone_srf_build)
add_subdirectory(../../libs/android-srf android_srf_build)
add_subdirectory(../../libs/picam-srf picam_srf_build)  # libcamera 가 있으면 picam_srf::hardware 도
add_subdirectory(../../libs/realsense-srf realsense_srf_build)  # librealsense2 가 있으면 realsense_srf::hardware 도
add_subdirectory(../../libs/srf-simulator srf_simulator_build)  # 첫 빌드는 MuJoCo 를 받아 빌드한다 (몇 분)
if(MULTI_CONTROL_BUILD_VIZ_QT OR MULTI_CONTROL_BUILD_VIZ_TUI)
  add_subdirectory(../../libs/srf-system-agent srf_system_agent_build)  # Qt · 터미널 viz 의 자원 패널 (그 viz/)
endif()

set(_libs ${PROJECT_SOURCE_DIR}/../../libs)

# 2) 로봇 스택 (engine/): 하드웨어 장치 (OpenCR · LDS · RealSense — 실기든 시뮬레이터의 대역이든) 를 받아 드라이버 노드와 로봇 스택을 띄운다
add_library(multi_control_engine STATIC engine/engine.cpp)
target_include_directories(multi_control_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(multi_control_engine PUBLIC srf_engine::srf_engine srf_control::srf_control PRIVATE srf_mux::srf_mux srf_tf::srf_tf srf_localization::srf_localization srf_map::srf_map
  srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_cartographer::srf_cartographer srf_nav::srf_nav
  opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf iphone_srf::iphone_srf android_srf::android_srf picam_srf::picam_srf)
target_compile_options(multi_control_engine PRIVATE -Wall -Wextra -Wpedantic)

# 3) 시뮬레이터 (진실 화면 창, --headless 면 창 없이) — recycling-ws/simulator 와 같은 짜임 (./run-simulator.sh):
#    world (월드 → 메시) · render (3D 렌더러, CPU · GPU) · robots (로봇마다 파일 하나) · hardwares (실기 장치의 대역) · view (진실 화면 · 창) · panels
find_package(Qt6 6.4 REQUIRED COMPONENTS Core Gui Widgets OPTIONAL_COMPONENTS OpenGLWidgets)
# macOS SDK 에는 AGL.framework 가 없다 — Qt 가 WrapOpenGL 에 다시 넣는 것을 걷어낸다 (recycling-ws 와 같은 처리)
if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)
  get_target_property(_multi_control_wrap_libs WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
  if(_multi_control_wrap_libs)
    list(FILTER _multi_control_wrap_libs EXCLUDE REGEX "AGL")
    set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES INTERFACE_LINK_LIBRARIES "${_multi_control_wrap_libs}")
  endif()
endif()
# 하드웨어 레포의 시뮬 플러그인 (srf-simulator · Qt 뒤에 더해야 그 타깃을 본다): RealSense (+ 화면 탭) · LDS-03 · OpenCR · 폰 · 라즈베리파이 카메라
add_subdirectory(${_libs}/realsense-srf/simulator realsense_srf_simulator_build)
add_subdirectory(${_libs}/lds03-srf/simulator lds03_srf_simulator_build)
add_subdirectory(${_libs}/opencr-srf/simulator opencr_srf_simulator_build)
add_subdirectory(${_libs}/iphone-srf/simulator iphone_srf_simulator_build)
add_subdirectory(${_libs}/android-srf/simulator android_srf_simulator_build)
add_subdirectory(${_libs}/picam-srf/simulator picam_srf_simulator_build)

# 시뮬레이터: 월드 하나에 로봇 여러 대 (로봇마다 App). 렌더 · 진실 화면 = srf-simulator (render · scene), 장치 = 하드웨어 레포의 sim/
add_executable(multi_control_simulator simulator/main.cpp
  simulator/world/multi_control_world.cpp
  simulator/robots/turtlebot.cpp simulator/robots/turtlebot_manipulator.cpp simulator/robots/drone.cpp)
target_include_directories(multi_control_simulator PRIVATE simulator)
target_link_libraries(multi_control_simulator PRIVATE multi_control_engine srf_simulator::assets srf_simulator::robots srf_simulator::scene srf_tf::srf_tf Qt6::Widgets
  opencr_srf::opencr_srf lds03_srf::lds03_srf realsense_srf::realsense_srf
  opencr_srf::simulator lds03_srf::simulator realsense_srf::simulator realsense_srf::simulator_qt iphone_srf::simulator android_srf::simulator picam_srf::simulator)
target_compile_definitions(multi_control_simulator PRIVATE MULTI_CONTROL_DESCRIPTION_DIR="${CMAKE_CURRENT_SOURCE_DIR}/engine/description"
  MULTI_CONTROL_CONFIGS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/configs"
  MULTI_CONTROL_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts")
target_compile_options(multi_control_simulator PRIVATE -Wall -Wextra -Wpedantic)

foreach(lib srf-map srf-tf srf-localization srf-nav realsense-srf lds03-srf opencr-srf iphone-srf android-srf picam-srf)  # 라이브러리마다의 viz/ (두 번 더해도 된다)
  add_subdirectory(${_libs}/${lib}/viz ${CMAKE_CURRENT_BINARY_DIR}/${lib}_viz)
endforeach()
# viz 중앙 서버 (관제): 배차 · 교통 관제 노드 (viz/nodes/ — 노드마다 폴더) + 웹. App 이름 viz, 파일 = artifacts/viz (공유 지도 · 그래프 · 미션)
add_executable(multi_control_viz_web viz/web/main.cpp viz/web/fleet_web_plugin.cpp viz/web/rts_web_plugin.cpp viz/web/group_web_plugin.cpp viz/core/fleet_client.cpp viz/nodes/fleet/fleet.cpp viz/nodes/dispatcher/dispatcher_node.cpp viz/nodes/traffic_scheduler/traffic_scheduler_node.cpp viz/nodes/rts/rts_node.cpp viz/nodes/rts/gather.cpp viz/nodes/group/group_node.cpp)
target_include_directories(multi_control_viz_web PRIVATE viz)
target_link_libraries(multi_control_viz_web PRIVATE srf_nav::srf_nav srf_map::srf_map srf_viz::web srf_teleop::viz_web srf_map::viz_web srf_tf::viz_web srf_localization::viz_web srf_nav::viz_web realsense_srf::viz_web lds03_srf::viz_web opencr_srf::viz_web
  iphone_srf::viz_web android_srf::viz_web picam_srf::viz_web)
target_compile_definitions(multi_control_viz_web PRIVATE MULTI_CONTROL_VIZ_WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/viz/web"
  MULTI_CONTROL_VIZ_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts")
target_compile_options(multi_control_viz_web PRIVATE -Wall -Wextra -Wpedantic)
srf_viz_web_library(multi_control_viz_web "${CMAKE_CURRENT_SOURCE_DIR}")  # viz/web/front/*.ts → artifacts/viz/web/multi_control_ws.js

srf_engine_translations(multi_control_viz_web)  # artifacts/lang

# 시험: 배차 · 교통 관제 · RTS (cmake --build build --target multi_control_tests && build/multi_control_tests)
add_executable(multi_control_tests EXCLUDE_FROM_ALL tests/test_dispatcher.cpp tests/test_rts.cpp viz/nodes/rts/rts_node.cpp viz/nodes/rts/gather.cpp viz/core/fleet_client.cpp viz/nodes/fleet/fleet.cpp viz/nodes/dispatcher/dispatcher_node.cpp viz/nodes/traffic_scheduler/traffic_scheduler_node.cpp ${_libs}/srf-engine/tests/test_main.cpp)
target_include_directories(multi_control_tests PRIVATE viz ${_libs}/srf-engine/tests)
target_link_libraries(multi_control_tests PRIVATE srf_nav::srf_nav srf_map::srf_map)
target_compile_definitions(multi_control_tests PRIVATE MULTI_CONTROL_VIZ_ARTIFACTS="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/viz")
target_compile_options(multi_control_tests PRIVATE -Wall -Wextra -Wpedantic)
srf_engine_translations(multi_control_tests)

# Qt viz (./run-viz-qt.sh): srf-viz Qt 뷰어 + 라이브러리 패널. App 에 바로 붙는다 (--server 여러 번)
if(MULTI_CONTROL_BUILD_VIZ_QT AND TARGET srf_viz::qt)
  add_executable(multi_control_viz_qt viz/qt/main.cpp viz/qt/fleet/fleet_plugin.cpp viz/qt/fleet/fleet_panel.cpp viz/core/fleet_client.cpp)
  target_include_directories(multi_control_viz_qt PRIVATE viz)
  target_link_libraries(multi_control_viz_qt PRIVATE srf_viz::qt srf_viz::qt_plugins srf_teleop::viz_qt srf_nav::viz_qt srf_map::viz_qt srf_tf::viz_qt srf_localization::viz_qt
    srf_system_agent::viz_qt opencr_srf::viz_qt lds03_srf::viz_qt realsense_srf::viz_qt iphone_srf::viz_qt android_srf::viz_qt picam_srf::viz_qt)
  srf_engine_translations(multi_control_viz_qt)
  target_compile_options(multi_control_viz_qt PRIVATE -Wall -Wextra -Wpedantic)
  add_executable(multi_control_viz_qt_tests EXCLUDE_FROM_ALL tests/test_fleet_panel.cpp viz/qt/fleet/fleet_panel.cpp viz/core/fleet_client.cpp ${_libs}/srf-engine/tests/test_main.cpp)
  target_include_directories(multi_control_viz_qt_tests PRIVATE viz ${_libs}/srf-engine/tests)
  target_link_libraries(multi_control_viz_qt_tests PRIVATE srf_viz::qt)
  target_compile_options(multi_control_viz_qt_tests PRIVATE -Wall -Wextra -Wpedantic)
  srf_engine_translations(multi_control_viz_qt_tests)
endif()
# 터미널 viz (./run-viz-tui.sh): srf-viz TUI 기본 기능 (srf_viz::features_tui) + 라이브러리 기능 (<lib>::viz_tui)
if(MULTI_CONTROL_BUILD_VIZ_TUI AND TARGET srf_viz::features_tui)
  add_executable(multi_control_viz_tui viz/tui/main.cpp)
  target_link_libraries(multi_control_viz_tui PRIVATE srf_viz::features_tui srf_teleop::viz_tui srf_nav::viz_tui srf_tf::viz_tui srf_localization::viz_tui
    srf_map::viz_tui srf_system_agent::viz_tui opencr_srf::viz_tui lds03_srf::viz_tui realsense_srf::viz_tui iphone_srf::viz_tui android_srf::viz_tui picam_srf::viz_tui)
  target_compile_options(multi_control_viz_tui PRIVATE -Wall -Wextra -Wpedantic)
endif()
